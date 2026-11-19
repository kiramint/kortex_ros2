#!/usr/bin/env python3
"""Move the last three Gen3 joints back and forth through ServoJ.

The script publishes /servoj at 33 Hz. joint_5, joint_6 and joint_7 travel
+30 degrees from the pose captured at start, then return. The other joints
hold that captured pose. 33 Hz is the command rate. A full out-and-back cycle
defaults to 2 seconds. The default cosine profile has zero velocity at each
turnaround. ServoJ tuning fields can be supplied explicitly or left at zero
to use the driver's defaults.
"""

import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState

from kortex_bringup.msg import ServoJ
from kortex_bringup.msg import RobotState

MOVING_JOINTS = ("joint_5", "joint_6", "joint_7")
# Same limits as config/gen3_7dof.yaml. Radians.
JOINT_LIMITS = {
    "joint_5": (-2.0 * math.pi, 2.0 * math.pi),
    "joint_6": (-2.09, 2.09),
    "joint_7": (-2.0 * math.pi, 2.0 * math.pi),
}
LIMIT_MARGIN = 0.02


def joint_key(name):
    for suffix in ("joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6", "joint_7"):
        if name == suffix or name.endswith("_" + suffix) or name.endswith(suffix):
            return suffix
    return None


class WristReciprocate(Node):
    def __init__(self):
        super().__init__("servoj_wrist_reciprocate")
        self.names = None
        self.positions = None
        self.state_stamp = 0.0
        self.robot_state = None
        self.robot_stamp = 0.0
        self.create_subscription(JointState, "/joint_states", self._on_joint_state, 10)
        self.create_subscription(RobotState, "/robot_states", self._on_robot_state, 10)
        self.publisher = self.create_publisher(ServoJ, "/servoj", qos_profile_sensor_data)

    def _on_joint_state(self, message):
        if len(message.name) != len(message.position) or len(message.name) < 7:
            return
        keys = [joint_key(name) for name in message.name]
        if any(key is None for key in keys):
            return
        if len(set(keys)) != len(keys):
            return
        self.names = list(message.name)
        self.positions = list(message.position)
        self.state_stamp = time.monotonic()

    def _on_robot_state(self, message):
        self.robot_state = message
        self.robot_stamp = time.monotonic()

    def ready(self):
        state = self.robot_state
        return (self.positions is not None and state is not None
                and time.monotonic() - self.state_stamp < 0.5
                and time.monotonic() - self.robot_stamp < 0.5
                and state.control_mode == "position"
                and not any(state.fault_bank_a) and not any(state.fault_bank_b))

    def poll(self):
        # Drain both feedback subscriptions without blocking the command timer.
        for _ in range(12):
            rclpy.spin_once(self, timeout_sec=0.0)

    def wait_for_state(self, timeout_sec):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline and rclpy.ok():
            if self.ready() and self.publisher.get_subscription_count() > 0:
                return True
            rclpy.spin_once(self, timeout_sec=0.1)
        return False

    def publish_positions(self, positions, dt, lookahead_time, gain):
        message = ServoJ()
        message.position = positions
        message.dt = dt
        message.lookahead_time = lookahead_time
        message.gain = gain
        self.publisher.publish(message)


def stroke_offset(elapsed, period, stroke, profile="cosine"):
    phase = math.fmod(elapsed, period) / period
    if profile == "cosine":
        return 0.5 * stroke * (1.0 - math.cos(2.0 * math.pi * phase))
    if phase < 0.5:
        return stroke * (phase / 0.5)
    return stroke * ((1.0 - phase) / 0.5)


def feasible_stroke(names, positions, requested):
    stroke = requested
    for name, position in zip(names, positions):
        key = joint_key(name)
        if key not in MOVING_JOINTS:
            continue
        lower, upper = JOINT_LIMITS[key]
        if requested >= 0.0:
            room = upper - LIMIT_MARGIN - position
        else:
            room = position - (lower + LIMIT_MARGIN)
        room = max(0.0, room)
        if room < abs(stroke):
            stroke = math.copysign(room, requested)
    return stroke


def run(args):
    node = WristReciprocate()
    if not node.wait_for_state(5.0):
        node.get_logger().error("waiting for fresh, fault-free position-mode feedback and /servoj subscriber timed out")
        node.destroy_node()
        return 1

    names = list(node.names)
    home = list(node.positions)
    if not all(math.isfinite(position) for position in home):
        node.get_logger().error("joint feedback contains a nonfinite position")
        node.destroy_node()
        return 1
    requested = math.radians(args.stroke_deg)
    stroke = feasible_stroke(names, home, requested)
    if abs(stroke) < math.radians(1.0):
        node.get_logger().error(
            "the last three joints have less than 1 degree of room for this stroke")
        node.destroy_node()
        return 1
    if abs(stroke - requested) > 1e-6:
        node.get_logger().warn(
            "stroke reduced from %.2f deg to %.2f deg so joint_6 stays inside its limit"
            % (args.stroke_deg, math.degrees(abs(stroke))))

    moving = []
    for name, position in zip(names, home):
        key = joint_key(name)
        if key in MOVING_JOINTS:
            moving.append("%s %.2f deg" % (name, math.degrees(position)))
    node.get_logger().info(
        "command rate %.1f Hz, stroke %.2f deg, cycle %.2f s, profile %s, start [%s]"
        % (args.rate, math.degrees(abs(stroke)), args.period, args.profile, ", ".join(moving)))

    publish_dt = 1.0 / args.rate
    dt = publish_dt if args.dt is None else args.dt
    node.get_logger().info(
        "ServoJ dt=%g, lookahead_time=%g, gain=%g (zero uses driver default)"
        % (dt, args.lookahead_time, args.gain))
    def publish(command):
        node.publish_positions(command, dt, args.lookahead_time, args.gain)

    command = list(home)
    started = time.perf_counter()
    next_tick = started
    try:
        while rclpy.ok():
            node.poll()
            if not node.ready():
                node.get_logger().error("feedback stale, mode changed or actuator fault; stopping the test")
                node.destroy_node()
                return 1
            elapsed = time.perf_counter() - started
            if args.cycles > 0 and elapsed / args.period >= args.cycles:
                break
            offset = stroke_offset(elapsed, args.period, stroke, args.profile)
            command = []
            for name, position in zip(names, home):
                key = joint_key(name)
                command.append(position + offset if key in MOVING_JOINTS else position)
            publish(command)
            next_tick += publish_dt
            delay = next_tick - time.perf_counter()
            if delay > 0.0:
                time.sleep(delay)
            else:
                next_tick = time.perf_counter()
    except KeyboardInterrupt:
        pass

    # Blend back from the last commanded pose instead of sending a step to home.
    return_start = time.perf_counter()
    return_from = list(command)
    while rclpy.ok() and time.perf_counter() - return_start < args.return_sec + args.settle_sec:
        node.poll()
        if not node.ready():
            node.get_logger().error("feedback stale, mode changed or actuator fault during return")
            node.destroy_node()
            return 1
        phase = min(1.0, (time.perf_counter() - return_start) / args.return_sec)
        blend = 0.5 * (1.0 - math.cos(math.pi * phase))
        publish([a + blend * (b - a) for a, b in zip(return_from, home)])
        time.sleep(publish_dt)
    if rclpy.ok():
        publish(home)
    node.poll()
    error_deg = max(math.degrees(abs(a - b)) for a, b in zip(node.positions, home))
    node.get_logger().info("return finished; measured max start-pose error %.3f deg" % error_deg)
    node.destroy_node()
    return 0 if error_deg < 1.0 else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rate", type=float, default=33.0, help="ServoJ publish rate in Hz")
    parser.add_argument("--stroke-deg", type=float, default=30.0, help="one-way travel in degrees")
    parser.add_argument("--period", type=float, default=2.0, help="seconds for one out-and-back cycle")
    parser.add_argument("--profile", choices=("cosine", "triangle"), default="cosine", help="cosine gives smooth turnarounds; triangle reproduces the original input")
    parser.add_argument("--dt", type=float, default=None, help="ServoJ target time; default 1/rate, 0 uses driver default")
    parser.add_argument("--lookahead-time", type=float, default=0.0, help="ServoJ smoothing time; 0 uses driver default")
    parser.add_argument("--gain", type=float, default=0.0, help="ServoJ gain; 0 uses driver default")
    parser.add_argument("--cycles", type=float, default=0.0, help="stop after this many cycles; 0 runs until Ctrl-C")
    parser.add_argument("--return-sec", type=float, default=1.5, help="seconds for a smooth return to the start pose")
    parser.add_argument("--settle-sec", type=float, default=1.0, help="seconds holding the start target after return")
    args = parser.parse_args()
    values = [args.rate, args.period, args.stroke_deg, args.cycles, args.return_sec,
              args.settle_sec, args.lookahead_time, args.gain]
    if args.dt is not None:
        values.append(args.dt)
    if not all(math.isfinite(value) for value in values):
        parser.error("all numeric arguments must be finite")
    if args.rate <= 0.0 or args.period <= 0.0 or args.stroke_deg == 0.0 or args.return_sec <= 0.0:
        parser.error("rate, period and return-sec must be positive; stroke-deg must not be 0")
    if min(args.cycles, args.settle_sec, args.lookahead_time, args.gain) < 0.0 or (args.dt is not None and args.dt < 0.0):
        parser.error("cycles, settle-sec and ServoJ parameters must be nonnegative")
    factor = math.pi if args.profile == "cosine" else 2.0
    peak_speed = factor * abs(args.stroke_deg) / args.period
    return_speed = math.pi * abs(args.stroke_deg) / (2.0 * args.return_sec)
    if max(peak_speed, return_speed) > math.degrees(1.2218):
        parser.error("requested profile or return exceeds the 70 deg/s wrist limit; increase period/return-sec")

    # Let Python raise KeyboardInterrupt so the return phase can still publish.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        code = run(args)
    finally:
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(code)


if __name__ == "__main__":
    main()
