from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    control_mode = LaunchConfiguration("control_mode")
    robot_ip = LaunchConfiguration("robot_ip")
    config = PathJoinSubstitution([
        FindPackageShare("kortex_bringup"),
        "config",
        "gen3_7dof.yaml",
    ])
    return LaunchDescription([
        DeclareLaunchArgument("robot_ip", default_value="192.168.1.10"),
        DeclareLaunchArgument("control_mode", default_value="position"),
        Node(
            package="kortex_bringup",
            executable="kortex_driver",
            name="kortex_driver",
            output="screen",
            parameters=[
                config,
                {
                    "robot_ip": robot_ip,
                    "control_mode": control_mode,
                    "trajectory_action_name": "kortex_controller/follow_joint_trajectory"
                },
            ],
        ),
    ])
