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
        DeclareLaunchArgument("control_mode", default_value="position",
            choices=["position", "velocity", "cartesian_impedance"]),
        Node(
            package="kortex_bringup",
            executable="kortex_driver",
            name="kortex_driver",
            output="screen",
            parameters=[
                config,
                {
                    "robot_ip": robot_ip,
                    "username": "admin",
                    "password": "admin",
                    "control_mode": control_mode,
                    "trajectory_action_name": "kortex_controller/follow_joint_trajectory",

                    # 连接端口与关节名称前缀。
                    "port": 10000,
                    "port_realtime": 10001,
                    "joint_prefix": "",

                    # 控制及状态发布频率（Hz）。
                    "cycle_hz": 1000.0,
                    "joint_state_publish_rate": 100.0,
                    "robot_state_publish_rate": 50.0,

                    # 指令超时（s）。
                    "speedj_timeout": 0.1,
                    "torque_timeout": 0.05,

                    # 33 Hz ServoJ 默认值；话题中的有效正值逐字段优先。
                    "servoj_dt": 0.03,
                    "servoj_lookahead_time": 0.1,
                    "servoj_gain": 300.0,
                    "default_goal_tolerance": 0.01,  # rad

                    # ServoL：位置模式经 IK，阻抗模式直接使用笛卡尔目标。
                    "servol_dt": 0.03,
                    "servol_lookahead_time": 0.1,
                    "servol_gain": 300.0,
                    "urdf_path": PathJoinSubstitution([
                        FindPackageShare("kortex_bringup"), "urdf", "gen3_2f85.urdf",
                    ]),
                    "base_frame": "gen3_base_link",
                    "control_frame": "gen3_end_effector_link",
                    "cartesian_stiffness": [500.0, 500.0, 500.0, 100.0, 100.0, 100.0],
                    "cartesian_damping": [20.0, 20.0, 20.0, 4.472135955, 4.472135955, 4.472135955],
                    "nullspace_stiffness": 5.0,
                    "nullspace_damping": 4.472135955,
                    "pseudoinverse_damping": 0.0001,
                    "impedance_clear_faults_on_startup": True,
                    "ik_max_iterations": 12,
                    "ik_timeout": 0.0006,  # 每个控制周期的 IK 预算，s
                    "ik_position_tolerance": 0.0001,  # m
                    "ik_orientation_tolerance": 0.001,  # rad
                    "ik_damping": 0.001,

                    # Gen3 7 自由度关节配置，与 gen3_7dof.yaml 一致。
                    "joint_names": [
                        "joint_1", "joint_2", "joint_3", "joint_4",
                        "joint_5", "joint_6", "joint_7",
                    ],
                    "unlimited_rotation": [1, 0, 1, 0, 1, 0, 1],
                    "lower_limits": [  # rad
                        -6.28318530718, -2.24, -6.28318530718, -2.57,
                        -6.28318530718, -2.09, -6.28318530718,
                    ],
                    "upper_limits": [  # rad
                        6.28318530718, 2.24, 6.28318530718, 2.57,
                        6.28318530718, 2.09, 6.28318530718,
                    ],
                    "max_velocity": [  # rad/s
                        1.3963, 1.3963, 1.3963, 1.3963, 1.2218, 1.2218, 1.2218,
                    ],
                    "max_effort": [39.0, 39.0, 39.0, 39.0, 9.0, 9.0, 9.0],  # N·m
                },
            ],
        ),
    ])
