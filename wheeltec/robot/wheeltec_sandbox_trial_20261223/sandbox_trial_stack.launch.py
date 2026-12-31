"""Standalone sandbox trial ROS 2 stack (vehicle-specific base/lidar + IMU + EKF + AMCL).

Unlike the perception-only frozen module.launch.py, /cmd_vel is left unblocked when
enable_cmd_vel:=true, while auto-recharge topics remain isolated under /wheeltec_bench_blocked/.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _build_nodes(context):
    map_yaml = LaunchConfiguration("map_yaml").perform(context)
    amcl_params = LaunchConfiguration("amcl_params").perform(context)
    enable_cmd_vel = LaunchConfiguration("enable_cmd_vel").perform(context).lower() == "true"
    blocked = "/wheeltec_bench_blocked/sandbox_trial_isolated"

    base_share = Path(share("turn_on_wheeltec_robot"))
    urdf_path = Path(share("wheeltec_robot_urdf")) / "urdf/mini_akm_robot.urdf"

    base_remaps = [
        ("imu/data_raw", "imu/data_board"),
        ("red_vel", f"{blocked}/red_vel"),
        ("robot_recharge_flag", f"{blocked}/robot_recharge_flag"),
        ("/set_charge", f"{blocked}/set_charge"),
    ]
    if not enable_cmd_vel:
        base_remaps.append(("cmd_vel", f"{blocked}/cmd_vel"))

    def static_tf(name, parent, child, xyz):
        return Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name=name,
            arguments=[*xyz, "0", "0", "0", parent, child],
            parameters=[{"use_sim_time": False}],
            respawn=False,
        )

    return [
        # Model & static TFs (identical to frozen car1-tfphase1/model_tf.launch.py)
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="wheeltec_bench_model",
            parameters=[{"robot_description": urdf_path.read_text(encoding="utf-8"), "use_sim_time": False}],
            respawn=False,
        ),
        static_tf("wheeltec_bench_base_link", "base_footprint", "base_link", ["0", "0", "0"]),
        static_tf("wheeltec_bench_gyro", "base_footprint", "gyro_link", ["0", "0", "0"]),
        static_tf("wheeltec_bench_laser", "base_footprint", "laser", ["0.05134", "0", "0.09452"]),
        # Use the frozen driver selected by this vehicle's overlay.
        Node(
            package="turn_on_wheeltec_robot",
            executable="wheeltec_robot_node",
            parameters=[{
                "usart_port_name": "/dev/wheeltec_controller",
                "serial_baud_rate": 115200,
                "robot_frame_id": "base_footprint",
                "odom_frame_id": "odom_combined",
                "cmd_vel": "cmd_vel",
                "akm_cmd_vel": "none",
                "odom_x_scale": 1.0,
                "odom_y_scale": 1.0,
                "odom_z_scale_positive": 1.0,
                "odom_z_scale_negative": 1.0,
            }],
            remappings=base_remaps,
            respawn=False,
            output="screen",
        ),
        # External Yesense IMU
        Node(
            package="yesense_std_ros2",
            executable="yesense_node_publisher",
            name="yesense_pub",
            parameters=[str(Path(share("yesense_std_ros2")) / "config/yesense_config.yaml")],
            respawn=False,
            output="screen",
        ),
        # Use the lidar from the same vehicle's overlay.
        Node(
            package="lslidar_driver",
            executable="lslidar_driver_node",
            name="lslidar_driver_node",
            parameters=[str(Path(share("lslidar_driver")) / "params/lidar_uart_ros2/lsn10p.yaml")],
            respawn=False,
            output="screen",
        ),
        # EKF local fusion (/odom_combined + dynamic odom_combined -> base_footprint)
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            parameters=[str(base_share / "config/ekf_nav.yaml"), {"use_sim_time": False}],
            remappings=[("/odometry/filtered", "/odom_combined")],
            respawn=False,
            output="screen",
        ),
        # Map server + AMCL localization (set_initial_pose: false)
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="bench_map_server",
            parameters=[{
                "yaml_filename": map_yaml,
                "frame_id": "map",
                "topic_name": "/bench_map",
                "use_sim_time": False,
            }],
            respawn=False,
            output="screen",
        ),
        Node(
            package="nav2_amcl",
            executable="amcl",
            name="bench_amcl",
            parameters=[amcl_params, {"use_sim_time": False}],
            respawn=False,
            output="screen",
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="bench_map_lifecycle",
            parameters=[{
                "autostart": True,
                "use_sim_time": False,
                "node_names": ["bench_map_server", "bench_amcl"],
            }],
            respawn=False,
            output="screen",
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("map_yaml"),
        DeclareLaunchArgument("amcl_params"),
        DeclareLaunchArgument("enable_cmd_vel", default_value="false"),
        OpaqueFunction(function=_build_nodes),
    ])
