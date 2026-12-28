import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_sim_time_param = ParameterValue(use_sim_time, value_type=bool)

    airsim_ip = LaunchConfiguration("airsim_ip")
    airsim_port = LaunchConfiguration("airsim_port")
    vehicle_name = LaunchConfiguration("vehicle_name")
    lidar_name = LaunchConfiguration("lidar_name")
    publish_scan = LaunchConfiguration("publish_scan")
    ignore_collision = LaunchConfiguration("ignore_collision")

    keyboard_enabled = LaunchConfiguration("keyboard_enabled")
    keyboard_backend = LaunchConfiguration("keyboard_backend")

    teleop_share = get_package_share_directory("ugv_teleop")

    keyboard_config = os.path.join(teleop_share, "config", "keyboard_teleop.yaml")

    try:
        launch_tty_device = os.ttyname(0)
    except OSError:
        launch_tty_device = ""

    bridge = Node(
        package="ugv_airsim_bridge",
        executable="bridge_node",
        name="ugv_airsim_bridge",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time_param,
                "airsim_ip": airsim_ip,
                "airsim_port": airsim_port,
                "vehicle_name": vehicle_name,
                "lidar_name": lidar_name,
                "publish_scan": ParameterValue(publish_scan, value_type=bool),
                "ignore_collision": ParameterValue(ignore_collision, value_type=bool),
                "cmd_vel_topic": "/ugv/cmd_vel",
                "odom_frame_id": "ugv_odom",
                "base_frame_id": "ugv_base_footprint",
                "imu_frame_id": "ugv_imu_link",
                "scan_frame_id": "ugv_laser",
            }
        ],
    )

    keyboard_gui = Node(
        package="ugv_teleop",
        executable="keyboard_gui_teleop_node",
        name="keyboard_gui_teleop_node",
        output="screen",
        parameters=[keyboard_config, {"use_sim_time": use_sim_time_param}],
        condition=IfCondition(
            PythonExpression(
                [
                    '"',
                    keyboard_enabled,
                    '" == "true" and "',
                    keyboard_backend,
                    '" == "gui"',
                ]
            )
        ),
    )

    keyboard_tty = Node(
        package="ugv_teleop",
        executable="keyboard_tty_teleop_node",
        name="keyboard_tty_teleop_node",
        output="screen",
        emulate_tty=True,
        parameters=[
            keyboard_config,
            {
                "use_sim_time": use_sim_time_param,
                "tty_device_path": launch_tty_device,
            },
        ],
        condition=IfCondition(
            PythonExpression(
                [
                    '"',
                    keyboard_enabled,
                    '" == "true" and "',
                    keyboard_backend,
                    '" == "tty"',
                ]
            )
        ),
    )

    keyboard_evdev = Node(
        package="ugv_teleop",
        executable="keyboard_teleop_node",
        name="keyboard_teleop_node",
        output="screen",
        emulate_tty=True,
        parameters=[keyboard_config, {"use_sim_time": use_sim_time_param}],
        condition=IfCondition(
            PythonExpression(
                [
                    '"',
                    keyboard_enabled,
                    '" == "true" and "',
                    keyboard_backend,
                    '" == "evdev_legacy"',
                ]
            )
        ),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("airsim_ip", default_value="127.0.0.1"),
            DeclareLaunchArgument("airsim_port", default_value="41451"),
            DeclareLaunchArgument("vehicle_name", default_value="Car1"),
            DeclareLaunchArgument("lidar_name", default_value="Lidar1"),
            DeclareLaunchArgument("publish_scan", default_value="true"),
            DeclareLaunchArgument("ignore_collision", default_value="false"),
            DeclareLaunchArgument("keyboard_enabled", default_value="true"),
            DeclareLaunchArgument("keyboard_backend", default_value="tty"),
            bridge,
            keyboard_gui,
            keyboard_tty,
            keyboard_evdev,
        ]
    )
