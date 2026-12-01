from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    urdf = PathJoinSubstitution([
        FindPackageShare("kortex_description"),
        "robots", 
        "gen3_only.urdf",
    ])
    return LaunchDescription([
        Node(
            package="kortex_bringup",
            executable="ee_force_estimator",
            name="ee_force_estimator",
            output="screen",
            parameters=[{
                "urdf_path": urdf,
                "estimation_frame": "tool_frame",
                "joint_names": [
                    "joint_1", "joint_2", "joint_3", "joint_4",
                    "joint_5", "joint_6", "joint_7",
                ],
                "velocity_filter_cutoff_hz": 5.0,
                "jacobian_damping": 1.0e-4,
            }],
        ),
    ])
