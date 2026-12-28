import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from ugv_bringup.launch_helpers import create_global_to_ugv_map_tf_action


def optional_package_share_directory(package_name: str):
    try:
        return get_package_share_directory(package_name)
    except PackageNotFoundError:
        return None


def generate_launch_description():
    robot_prefix = "ugv_"
    odom_frame = f"{robot_prefix}odom"
    base_footprint_frame = f"{robot_prefix}base_footprint"
    imu_frame = f"{robot_prefix}imu_link"

    use_sim_time = LaunchConfiguration("use_sim_time")
    use_foxglove = LaunchConfiguration("use_foxglove")
    use_lidar = LaunchConfiguration("use_lidar")
    use_airsim_bridge = LaunchConfiguration("use_airsim_bridge")
    use_joy_teleop = LaunchConfiguration("use_joy_teleop")
    keyboard_enabled = LaunchConfiguration("keyboard_enabled")
    keyboard_backend = LaunchConfiguration("keyboard_backend")
    publish_robot_model = LaunchConfiguration("publish_robot_model")
    publish_joint_states = LaunchConfiguration("publish_joint_states")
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

    bringup_share = get_package_share_directory("ugv_bringup")
    description_share = get_package_share_directory("ugv_description")
    use_sim_time_param = ParameterValue(use_sim_time, value_type=bool)

    ekf_config_path = os.path.join(bringup_share, "config", "ekf.yaml")
    foxglove_bridge_config_path = os.path.join(bringup_share, "config", "foxglove", "bridge.yaml")
    twist_mux_config_path = os.path.join(bringup_share, "config", "twist_mux.yaml")

    urdf_file = os.path.join(description_share, "urdf", "ugv.xacro")
    robot_description = ParameterValue(
        Command(["xacro", " ", urdf_file, " prefix:=", robot_prefix]),
        value_type=str,
    )

    joint_state_publisher = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description, "use_sim_time": use_sim_time_param}],
        remappings=[
            ("/joint_states", "/ugv/joint_states"),
            ("/robot_description", "/ugv/robot_description"),
        ],
        condition=IfCondition(publish_joint_states),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description, "use_sim_time": use_sim_time_param}],
        remappings=[
            ("/joint_states", "/ugv/joint_states"),
            ("/robot_description", "/ugv/robot_description"),
        ],
        condition=IfCondition(publish_robot_model),
    )

    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[
            ekf_config_path,
            {"use_sim_time": use_sim_time_param},
            {"odom0": odom0},
            {"imu0": imu0},
        ],
        remappings=[("/odometry/filtered", "/ugv/odometry/filtered")],
    )

    foxglove_bridge = Node(
        package="foxglove_bridge",
        executable="foxglove_bridge",
        name="foxglove_bridge_node",
        output="screen",
        parameters=[foxglove_bridge_config_path, {"use_sim_time": use_sim_time_param}],
        condition=IfCondition(use_foxglove),
    )

    joy_teleop_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_share, "launch", "joy_teleop.launch.py")),
        launch_arguments={"use_sim_time": use_sim_time}.items(),
        condition=IfCondition(use_joy_teleop),
    )
    keyboard_teleop_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_share, "launch", "keyboard_teleop.launch.py")),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "keyboard_backend": keyboard_backend,
        }.items(),
        condition=IfCondition(keyboard_enabled),
    )
    lslidar_share = optional_package_share_directory("lslidar_driver")
    lslidar_launch = None
    lslidar_missing_notice = None
    if lslidar_share is not None:
        lslidar_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(lslidar_share, "launch", "lslidar_launch.py")
            ),
            condition=IfCondition(use_lidar),
        )
    else:
        lslidar_missing_notice = LogInfo(
            condition=IfCondition(use_lidar),
            msg=(
                "lslidar_driver package not found; continuing without launching "
                "the physical lidar driver."
            ),
        )

    twist_mux_node = Node(
        package="twist_mux",
        executable="twist_mux",
        name="twist_mux",
        output="screen",
        parameters=[twist_mux_config_path, {"use_sim_time": use_sim_time_param}],
        remappings=[("cmd_vel_out", "/ugv/cmd_vel_safe")],
    )

    base_driver_node = Node(
        package="ugv_base_driver",
        executable="ugv_base_driver_node",
        name="base_driver",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time_param,
                "odom_frame_id": odom_frame,
                "robot_frame_id": base_footprint_frame,
                "imu_frame_id": imu_frame,
            }
        ],
        remappings=[("/ugv/cmd_vel", "/ugv/cmd_vel_safe")],
        condition=UnlessCondition(use_airsim_bridge),
    )

    airsim_bridge_node = Node(
        package="ugv_airsim_bridge",
        executable="bridge_node",
        name="ugv_airsim_bridge",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time_param,
                "airsim_ip": airsim_ip,
                "airsim_port": airsim_port,
                "vehicle_name": airsim_vehicle_name,
                "lidar_name": airsim_lidar_name,
                "cmd_vel_topic": "/ugv/cmd_vel_safe",
                "ignore_collision": ignore_collision,
                "odom_frame_id": odom_frame,
                "base_frame_id": base_footprint_frame,
                "imu_frame_id": imu_frame,
            }
        ],
        condition=IfCondition(use_airsim_bridge),
    )

    global_to_ugv_map_tf_action = create_global_to_ugv_map_tf_action(
        global_frame=global_frame,
        ugv_map_frame=ugv_map_frame,
        global_to_ugv_map=global_to_ugv_map,
        publish_global_map_tf=publish_global_map_tf,
    )

    actions = [
        DeclareLaunchArgument("use_sim_time", default_value=EnvironmentVariable("USE_SIM_TIME", default_value="false")),
        SetEnvironmentVariable("USE_SIM_TIME", use_sim_time),
        DeclareLaunchArgument("use_foxglove", default_value="true"),
        DeclareLaunchArgument("use_lidar", default_value="true"),
        DeclareLaunchArgument("use_airsim_bridge", default_value="false"),
        DeclareLaunchArgument("use_joy_teleop", default_value="true"),
        DeclareLaunchArgument("keyboard_enabled", default_value="false"),
        DeclareLaunchArgument("keyboard_backend", default_value="gui"),
        DeclareLaunchArgument("airsim_ip", default_value="127.0.0.1"),
        DeclareLaunchArgument("airsim_port", default_value="41451"),
        DeclareLaunchArgument("airsim_vehicle_name", default_value="Car1"),
        DeclareLaunchArgument("airsim_lidar_name", default_value="Lidar1"),
        DeclareLaunchArgument(
            "ignore_collision",
            default_value="false",
            description="Whether the AirSim pose-stepping bridge should bypass collision checks",
        ),
        DeclareLaunchArgument("odom0", default_value="/ugv/odom"),
        DeclareLaunchArgument("imu0", default_value="/ugv/imu"),
        DeclareLaunchArgument("publish_robot_model", default_value="true"),
        DeclareLaunchArgument("publish_joint_states", default_value="false"),
        DeclareLaunchArgument("global_frame", default_value="global"),
        DeclareLaunchArgument("ugv_map_frame", default_value="ugv_map"),
        DeclareLaunchArgument(
            "global_to_ugv_map",
            default_value="0,0,0,0,0,0",
            description="Static transform x,y,z,roll,pitch,yaw from global_frame to ugv_map_frame",
        ),
        DeclareLaunchArgument(
            "publish_global_map_tf",
            default_value="true",
            description="Whether to publish static transform from global_frame to ugv_map_frame",
        ),
        global_to_ugv_map_tf_action,
        twist_mux_node,
        base_driver_node,
        airsim_bridge_node,
        joint_state_publisher,
        robot_state_publisher,
        ekf_node,
        foxglove_bridge,
        joy_teleop_launch,
        keyboard_teleop_launch,
    ]

    if lslidar_launch is not None:
        actions.append(lslidar_launch)
    if lslidar_missing_notice is not None:
        actions.append(lslidar_missing_notice)

    return LaunchDescription(actions)
