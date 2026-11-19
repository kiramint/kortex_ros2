"""Run with: python3 -m unittest discover -s kortex_bringup/test -p test_servoj_wrist.py"""

import contextlib
import importlib.util
import io
import math
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

script = Path(__file__).resolve().parents[1] / "scripts" / "servoj_wrist_reciprocate.py"
spec = importlib.util.spec_from_file_location("servoj_wrist", script)
wrist = importlib.util.module_from_spec(spec)
spec.loader.exec_module(wrist)


class WristTest(unittest.TestCase):
    def test_cosine_turnarounds_have_zero_velocity_and_stay_in_stroke(self):
        stroke = math.radians(30.0)
        self.assertAlmostEqual(wrist.stroke_offset(0.0, 2.0, stroke), 0.0)
        self.assertAlmostEqual(wrist.stroke_offset(1.0, 2.0, stroke), stroke)
        self.assertAlmostEqual(wrist.stroke_offset(2.0, 2.0, stroke), 0.0)
        h = 1e-6
        for t in (0.0, 1.0, 2.0):
            velocity = (wrist.stroke_offset(t + h, 2.0, stroke)
                        - wrist.stroke_offset(t, 2.0, stroke)) / h
            self.assertLess(abs(velocity), 1e-5)
        for step in range(201):
            position = wrist.stroke_offset(step * 0.01, 2.0, stroke)
            self.assertGreaterEqual(position, 0.0)
            self.assertLessEqual(position, stroke)

    def test_publisher_preserves_explicit_and_default_fields(self):
        publisher = Mock()
        node = SimpleNamespace(publisher=publisher)
        for dt, lookahead, gain in ((0.02, 0.15, 200.0), (0.0, 0.0, 0.0)):
            wrist.WristReciprocate.publish_positions(node, [0.0] * 7, dt, lookahead, gain)
            message = publisher.publish.call_args.args[0]
            self.assertEqual(message.dt, dt)
            self.assertEqual(message.lookahead_time, lookahead)
            self.assertEqual(message.gain, gain)

    def test_stroke_respects_joint_six_limit_in_both_directions(self):
        self.assertAlmostEqual(wrist.feasible_stroke(["joint_6"], [2.0], 0.5), 0.07)
        self.assertAlmostEqual(wrist.feasible_stroke(["joint_6"], [-2.0], -0.5), -0.07)

    def test_invalid_arguments_fail_before_ros_initialization(self):
        for arguments in (
            ["--gain", "nan"], ["--dt", "inf"], ["--rate", "0"],
            ["--return-sec", "0"], ["--cycles", "-1"],
            ["--period", "0.1"], ["--return-sec", "0.1"],
        ):
            with self.subTest(arguments=arguments), \
                    patch("sys.argv", [str(script)] + arguments), \
                    patch.object(wrist.rclpy, "init") as initialize, \
                    contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as result:
                    wrist.main()
                self.assertEqual(result.exception.code, 2)
                initialize.assert_not_called()


if __name__ == "__main__":
    unittest.main()
