import os

from ament_index_python.packages import get_package_share_directory
from nav2_common.launch import RewrittenYaml
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
    SetLaunchConfiguration,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup_share = get_package_share_directory("ugv_bringup")
    nav2_share = get_package_share_directory("nav2_bringup")
    default_params_file = os.path.join(bringup_share, "config", "nav2_online_slam.yaml")
    default_rviz_config = os.path.join(bringup_share, "config", "rviz", "online_navigation.rviz")
    lattice_filepath = os.path.join(
        bringup_share,
        "config",
        "lattice_primitives",
        "ugv_omni_2cm_rich_lattice.json",
    )

    use_sim_time = LaunchConfiguration("use_sim_time")
    use_sim_time_param = ParameterValue(use_sim_time, value_type=bool)
    use_rviz = LaunchConfiguration("use_rviz")
    autostart = LaunchConfiguration("autostart")
    use_foxglove = LaunchConfiguration("use_foxglove")
    log_level = LaunchConfiguration("log_level")
    odom0 = LaunchConfiguration("odom0")
    imu0 = LaunchConfiguration("imu0")
    params_file = LaunchConfiguration("params_file")
    effective_params_file = LaunchConfiguration("effective_params_file")
    rviz_config = LaunchConfiguration("rviz_config")
    use_airsim_bridge = LaunchConfiguration("use_airsim_bridge")
    airsim_ip = LaunchConfiguration("airsim_ip")
    airsim_port = LaunchConfiguration("airsim_port")
    airsim_vehicle_name = LaunchConfiguration("airsim_vehicle_name")
    airsim_lidar_name = LaunchConfiguration("airsim_lidar_name")
    ignore_collision = LaunchConfiguration("ignore_collision")
    global_frame = LaunchConfiguration("global_frame")
    ugv_map_frame = LaunchConfiguration("ugv_map_frame")
    global_to_ugv_map = LaunchConfiguration("global_to_ugv_map")
    publish_global_map_tf = LaunchConfiguration("publish_global_map_tf")
    enable_goal_pose_service = LaunchConfiguration("enable_goal_pose_service")
    goal_pose_service_name = LaunchConfiguration("goal_pose_service_name")
    goal_pose_service_goal_topic = LaunchConfiguration(
        "goal_pose_service_goal_topic"
    )
    goal_pose_service_map_frame = LaunchConfiguration(
        "goal_pose_service_map_frame"
    )
    goal_pose_service_normalize_goal_yaw = LaunchConfiguration(
        "goal_pose_service_normalize_goal_yaw"
    )
    enable_relative_goal_service = LaunchConfiguration("enable_relative_goal_service")
    relative_goal_service_name = LaunchConfiguration("relative_goal_service_name")
    relative_goal_service_goal_topic = LaunchConfiguration(
        "relative_goal_service_goal_topic"
    )
    relative_goal_service_map_frame = LaunchConfiguration(
        "relative_goal_service_map_frame"
    )
    relative_goal_service_base_frame = LaunchConfiguration(
        "relative_goal_service_base_frame"
    )
    relative_goal_service_transform_timeout_sec = LaunchConfiguration(
        "relative_goal_service_transform_timeout_sec"
    )
    relative_goal_service_align_yaw_to_motion = LaunchConfiguration(
        "relative_goal_service_align_yaw_to_motion"
    )
    relative_goal_topic = LaunchConfiguration("relative_goal_topic")
    enable_geo_waypoint_mission = LaunchConfiguration("enable_geo_waypoint_mission")
    geo_waypoint_mission_topic = LaunchConfiguration("geo_waypoint_mission_topic")
    geo_waypoint_global_position_topic = LaunchConfiguration(
        "geo_waypoint_global_position_topic"
    )
    geo_waypoint_mission_status_topic = LaunchConfiguration(
        "geo_waypoint_mission_status_topic"
    )
    geo_waypoint_goal_service_name = LaunchConfiguration(
        "geo_waypoint_goal_service_name"
    )
    geo_waypoint_map_frame = LaunchConfiguration("geo_waypoint_map_frame")
    geo_waypoint_base_frame = LaunchConfiguration("geo_waypoint_base_frame")
    geo_waypoint_coordinate_mode = LaunchConfiguration("geo_waypoint_coordinate_mode")
    geo_waypoint_transform_timeout_sec = LaunchConfiguration(
        "geo_waypoint_transform_timeout_sec"
    )
    geo_waypoint_service_wait_timeout_sec = LaunchConfiguration(
        "geo_waypoint_service_wait_timeout_sec"
    )
    geo_waypoint_resolve_context_timeout_sec = LaunchConfiguration(
        "geo_waypoint_resolve_context_timeout_sec"
    )
    geo_waypoint_xy_goal_tolerance = LaunchConfiguration(
        "geo_waypoint_xy_goal_tolerance"
    )
    geo_waypoint_yaw_goal_tolerance = LaunchConfiguration(
        "geo_waypoint_yaw_goal_tolerance"
    )

    map_sanitizer = Node(
        package="ugv_bringup",
        executable="map_sanitizer",
        name="map_sanitizer",
        output="screen",
        parameters=[
            {
                "input_map_topic": "/map",
                "output_map_topic": "/ugv/map_sanitized",
                "output_map_metadata_topic": "/ugv/map_sanitized_metadata",
                "map_frame": ugv_map_frame,
            }
        ],
    )

    rewritten_params = RewrittenYaml(
        source_file=effective_params_file,
        param_rewrites={"lattice_filepath": lattice_filepath},
        convert_types=True,
    )

    def resolve_effective_params_file(context):
        resolved_params_file = params_file.perform(context).strip() or default_params_file
        return [SetLaunchConfiguration("effective_params_file", resolved_params_file)]

    base_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_share, "launch", "base.launch.py")),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "use_foxglove": use_foxglove,
            "use_lidar": PythonExpression(
                ["'false' if '", use_airsim_bridge, "' == 'true' else 'true'"]
            ),
            "use_airsim_bridge": use_airsim_bridge,
            "odom0": odom0,
            "imu0": imu0,
            "airsim_ip": airsim_ip,
            "airsim_port": airsim_port,
            "airsim_vehicle_name": airsim_vehicle_name,
            "airsim_lidar_name": airsim_lidar_name,
            "ignore_collision": ignore_collision,
            "global_frame": global_frame,
            "ugv_map_frame": ugv_map_frame,
            "global_to_ugv_map": global_to_ugv_map,
            "publish_global_map_tf": publish_global_map_tf,
        }.items(),
    )

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_share, "launch", "slam.launch.py")),
        launch_arguments={"use_sim_time": use_sim_time}.items(),
    )

    nav2_navigation_launch = GroupAction(
        actions=[
            SetRemap(src="cmd_vel", dst="/ugv/cmd_vel_nav"),
            SetRemap(src="/cmd_vel", dst="/ugv/cmd_vel_nav"),
            SetRemap(src="goal_pose", dst="/ugv/goal_pose"),
            SetRemap(src="/goal_pose", dst="/ugv/goal_pose"),
            SetRemap(src="clicked_point", dst="/ugv/clicked_point"),
            SetRemap(src="/clicked_point", dst="/ugv/clicked_point"),
            SetRemap(src="move_base_simple/goal", dst="/ugv/goal_pose"),
            SetRemap(src="/move_base_simple/goal", dst="/ugv/goal_pose"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(nav2_share, "launch", "navigation_launch.py")),
                launch_arguments={
                    "use_sim_time": use_sim_time,
                    "params_file": rewritten_params,
                    "autostart": autostart,
                    "log_level": log_level,
                }.items(),
            ),
        ]
    )

    rviz_launch = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config],
        output="screen",
        parameters=[{"use_sim_time": use_sim_time_param}],
        condition=IfCondition(use_rviz),
    )

    relative_goal_service = Node(
        package="ugv_bringup",
        executable="relative_goal_pose_service",
        name="relative_goal_pose_service",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time_param,
                "service_name": relative_goal_service_name,
                "goal_topic": relative_goal_service_goal_topic,
                "map_frame": relative_goal_service_map_frame,
                "base_frame": relative_goal_service_base_frame,
                "transform_timeout_sec": ParameterValue(
                    relative_goal_service_transform_timeout_sec,
                    value_type=float,
                ),
                "align_yaw_to_motion": ParameterValue(
                    relative_goal_service_align_yaw_to_motion,
                    value_type=bool,
                ),
                "relative_goal_topic": relative_goal_topic,
            }
        ],
        condition=IfCondition(enable_relative_goal_service),
    )

    goal_pose_service = Node(
        package="ugv_bringup",
        executable="goal_pose_service",
        name="goal_pose_service",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time_param,
                "service_name": goal_pose_service_name,
                "goal_topic": goal_pose_service_goal_topic,
                "map_frame": goal_pose_service_map_frame,
                "normalize_goal_yaw": ParameterValue(
                    goal_pose_service_normalize_goal_yaw,
                    value_type=bool,
                ),
            }
        ],
        condition=IfCondition(enable_goal_pose_service),
    )

    geo_waypoint_mission = Node(
        package="ugv_bringup",
        executable="geo_waypoint_mission",
        name="geo_waypoint_mission",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time_param,
                "mission_topic": geo_waypoint_mission_topic,
                "global_position_topic": geo_waypoint_global_position_topic,
                "mission_status_topic": geo_waypoint_mission_status_topic,
                "goal_service_name": geo_waypoint_goal_service_name,
                "map_frame": geo_waypoint_map_frame,
                "base_frame": geo_waypoint_base_frame,
                "coordinate_mode": geo_waypoint_coordinate_mode,
                "transform_timeout_sec": ParameterValue(
                    geo_waypoint_transform_timeout_sec,
                    value_type=float,
                ),
                "service_wait_timeout_sec": ParameterValue(
                    geo_waypoint_service_wait_timeout_sec,
                    value_type=float,
                ),
                "resolve_context_timeout_sec": ParameterValue(
                    geo_waypoint_resolve_context_timeout_sec,
                    value_type=float,
                ),
                "xy_goal_tolerance": ParameterValue(
                    geo_waypoint_xy_goal_tolerance,
                    value_type=float,
                ),
                "yaw_goal_tolerance": ParameterValue(
                    geo_waypoint_yaw_goal_tolerance,
                    value_type=float,
                ),
            }
        ],
        condition=IfCondition(enable_geo_waypoint_mission),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value=EnvironmentVariable("USE_SIM_TIME", default_value="false")),
            SetEnvironmentVariable("USE_SIM_TIME", use_sim_time),
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument("autostart", default_value="true"),
            DeclareLaunchArgument("use_foxglove", default_value="false"),
            DeclareLaunchArgument("use_airsim_bridge", default_value="false"),
            DeclareLaunchArgument("airsim_ip", default_value="127.0.0.1"),
            DeclareLaunchArgument("airsim_port", default_value="41451"),
            DeclareLaunchArgument("airsim_vehicle_name", default_value="Car1"),
            DeclareLaunchArgument("airsim_lidar_name", default_value="Lidar1"),
            DeclareLaunchArgument(
                "ignore_collision",
                default_value="false",
                description="Whether the AirSim pose-stepping bridge should bypass collision checks",
            ),
            DeclareLaunchArgument("log_level", default_value="info"),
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
            DeclareLaunchArgument(
                "enable_goal_pose_service",
                default_value="true",
            ),
            DeclareLaunchArgument(
                "goal_pose_service_name",
                default_value="/ugv/navigation/go_to_pose",
            ),
            DeclareLaunchArgument(
                "goal_pose_service_goal_topic",
                default_value="/ugv/goal_pose",
            ),
            DeclareLaunchArgument(
                "goal_pose_service_map_frame",
                default_value=ugv_map_frame,
            ),
            DeclareLaunchArgument(
                "goal_pose_service_normalize_goal_yaw",
                default_value="true",
            ),
            DeclareLaunchArgument(
                "enable_relative_goal_service",
                default_value="true",
            ),
            DeclareLaunchArgument(
                "relative_goal_service_name",
                default_value="/ugv/navigation/go_relative_xy",
            ),
            DeclareLaunchArgument(
                "relative_goal_service_goal_topic",
                default_value="/ugv/goal_pose",
            ),
            DeclareLaunchArgument(
                "relative_goal_service_map_frame",
                default_value=ugv_map_frame,
            ),
            DeclareLaunchArgument(
                "relative_goal_service_base_frame",
                default_value="ugv_base_footprint",
            ),
            DeclareLaunchArgument(
                "relative_goal_service_transform_timeout_sec",
                default_value="0.30",
            ),
            DeclareLaunchArgument(
                "relative_goal_service_align_yaw_to_motion",
                default_value="false",
            ),
            DeclareLaunchArgument(
                "relative_goal_topic",
                default_value="/ugv/navigation/relative_goal",
            ),
            DeclareLaunchArgument(
                "enable_geo_waypoint_mission",
                default_value="true",
            ),
            DeclareLaunchArgument(
                "geo_waypoint_mission_topic",
                default_value="/ugv/cmd/waypoint_mission_geo",
            ),
            DeclareLaunchArgument(
                "geo_waypoint_global_position_topic",
                default_value="/ugv/state/global_position",
            ),
            DeclareLaunchArgument(
                "geo_waypoint_mission_status_topic",
                default_value="/ugv/state/mission_status",
            ),
            DeclareLaunchArgument(
                "geo_waypoint_goal_service_name",
                default_value="/ugv/navigation/go_to_pose",
            ),
            DeclareLaunchArgument(
                "geo_waypoint_map_frame",
                default_value=ugv_map_frame,
            ),
            DeclareLaunchArgument(
                "geo_waypoint_base_frame",
                default_value="ugv_base_footprint",
            ),
            DeclareLaunchArgument(
                "geo_waypoint_coordinate_mode",
                default_value="gcj02",
            ),
            DeclareLaunchArgument(
                "geo_waypoint_transform_timeout_sec",
                default_value="0.30",
            ),
            DeclareLaunchArgument(
                "geo_waypoint_service_wait_timeout_sec",
                default_value="5.0",
            ),
            DeclareLaunchArgument(
                "geo_waypoint_resolve_context_timeout_sec",
                default_value="5.0",
            ),
            DeclareLaunchArgument(
                "geo_waypoint_xy_goal_tolerance",
                default_value="0.08",
            ),
            DeclareLaunchArgument(
                "geo_waypoint_yaw_goal_tolerance",
                default_value="0.10",
            ),
            DeclareLaunchArgument("params_file", default_value=default_params_file),
            DeclareLaunchArgument("effective_params_file", default_value=default_params_file),
            DeclareLaunchArgument("rviz_config", default_value=default_rviz_config),
            OpaqueFunction(function=resolve_effective_params_file),
            base_launch,
            slam_launch,
            nav2_navigation_launch,
            goal_pose_service,
            relative_goal_service,
            geo_waypoint_mission,
            map_sanitizer,
            rviz_launch,
        ]
    )
