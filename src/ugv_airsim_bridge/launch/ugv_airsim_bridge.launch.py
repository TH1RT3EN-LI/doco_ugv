from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    airsim_ip = LaunchConfiguration("airsim_ip")
    airsim_port = LaunchConfiguration("airsim_port")
    vehicle_name = LaunchConfiguration("vehicle_name")
    lidar_name = LaunchConfiguration("lidar_name")
    cmd_vel_topic = LaunchConfiguration("cmd_vel_topic")
    publish_scan = LaunchConfiguration("publish_scan")
    ignore_collision = LaunchConfiguration("ignore_collision")
    geodetic_output_mode = LaunchConfiguration("geodetic_output_mode")

    node = Node(
        package="ugv_airsim_bridge",
        executable="bridge_node",
        name="ugv_airsim_bridge",
        output="screen",
        parameters=[
            {
                "airsim_ip": airsim_ip,
                "airsim_port": airsim_port,
                "vehicle_name": vehicle_name,
                "lidar_name": lidar_name,
                "cmd_vel_topic": cmd_vel_topic,
                "publish_scan": ParameterValue(publish_scan, value_type=bool),
                "ignore_collision": ParameterValue(ignore_collision, value_type=bool),
                "geodetic_output_mode": geodetic_output_mode,
            }
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("airsim_ip", default_value="127.0.0.1"),
            DeclareLaunchArgument("airsim_port", default_value="41451"),
            DeclareLaunchArgument("vehicle_name", default_value="Car1"),
            DeclareLaunchArgument("lidar_name", default_value="Lidar1"),
            DeclareLaunchArgument("cmd_vel_topic", default_value="/ugv/cmd_vel"),
            DeclareLaunchArgument("publish_scan", default_value="true"),
            DeclareLaunchArgument("ignore_collision", default_value="false"),
            DeclareLaunchArgument("geodetic_output_mode", default_value="gcj02"),
            node,
        ]
    )
