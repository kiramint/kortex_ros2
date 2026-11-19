"""Catch stale or incorrectly named native ROS message extension modules."""
import unittest

from rclpy.type_support import check_is_valid_msg_type
from kortex_bringup.msg import RobotState, SendTorque, ServoJ, ServoL, SpeedJ


class GeneratedInterfaces(unittest.TestCase):
    def test_native_type_support_loads_for_every_command(self):
        for message in (ServoJ, ServoL, SpeedJ, SendTorque, RobotState):
            with self.subTest(message=message.__name__):
                check_is_valid_msg_type(message)


if __name__ == "__main__":
    unittest.main()
