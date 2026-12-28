import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration


def generate_launch_description():
    bringup_share = get_package_share_directory("ugv_bringup")

    use_sim_time = LaunchConfiguration("use_sim_time")
    use_foxglove = LaunchConfiguration("use_foxglove")
    use_joy_teleop = LaunchConfiguration("use_joy_teleop")
    keyboard_enabled = LaunchConfiguration("keyboard_enabled")
    keyboard_backend = LaunchConfiguration("keyboard_backend")

    odom0 = LaunchConfiguration("odom0")
    imu0 = LaunchConfiguration("imu0")

    global_frame = LaunchConfiguration("global_frame")
    ugv_map_frame = LaunchConfiguration("ugv_map_frame")
    global_to_ugv_map = LaunchConfiguration("global_to_ugv_map")
    publish_global_map_tf = LaunchConfiguration("publish_global_map_tf")

    airsim_ip = LaunchConfiguration("airsim_ip")
    airsim_port = LaunchConfiguration("airsim_port")
    airsim_vehicle_name = LaunchConfiguration("airsim_vehicle_name")
    airsim_lidar_name = LaunchConfiguration("airsim_lidar_name")
    ignore_collision = LaunchConfiguration("ignore_collision")

    base_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_share, "launch", "base.launch.py")),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "use_foxglove": use_foxglove,
            "use_lidar": "false",
            "use_airsim_bridge": "true",
            "use_joy_teleop": use_joy_teleop,
            "keyboard_enabled": keyboard_enabled,
            "keyboard_backend": keyboard_backend,
            "odom0": odom0,
            "imu0": imu0,
            "global_frame": global_frame,
            "ugv_map_frame": ugv_map_frame,
            "global_to_ugv_map": global_to_ugv_map,
            "publish_global_map_tf": publish_global_map_tf,
            "airsim_ip": airsim_ip,
            "airsim_port": airsim_port,
            "airsim_vehicle_name": airsim_vehicle_name,
            "airsim_lidar_name": airsim_lidar_name,
            "ignore_collision": ignore_collision,
        }.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value=EnvironmentVariable("USE_SIM_TIME", default_value="false"),
            ),
            SetEnvironmentVariable("USE_SIM_TIME", use_sim_time),
            DeclareLaunchArgument("use_foxglove", default_value="false"),
            DeclareLaunchArgument("use_joy_teleop", default_value="true"),
            DeclareLaunchArgument("keyboard_enabled", default_value="true"),
            DeclareLaunchArgument("keyboard_backend", default_value="tty"),
            DeclareLaunchArgument("odom0", default_value="/ugv/odom"),
            DeclareLaunchArgument("imu0", default_value="/ugv/imu"),
            DeclareLaunchArgument("global_frame", default_value="global"),
            DeclareLaunchArgument("ugv_map_frame", default_value="ugv_map"),
            DeclareLaunchArgument(
                "global_to_ugv_map",
                default_value="0,0,0,0,0,0",
                description="Static transform x,y,z,roll,pitch,yaw from global_frame to ugv_map_frame",
            ),
            DeclareLaunchArgument("publish_global_map_tf", default_value="true"),
            DeclareLaunchArgument("airsim_ip", default_value="127.0.0.1"),
            DeclareLaunchArgument("airsim_port", default_value="41451"),
            DeclareLaunchArgument("airsim_vehicle_name", default_value="Car1"),
            DeclareLaunchArgument("airsim_lidar_name", default_value="Lidar1"),
            DeclareLaunchArgument(
                "ignore_collision",
                default_value="false",
                description="Whether the AirSim pose-stepping bridge should bypass collision checks",
            ),
            base_launch,
        ]
    )
