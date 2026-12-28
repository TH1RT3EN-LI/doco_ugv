from __future__ import annotations

import logging
import math
import time
from dataclasses import dataclass
from typing import Optional

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, Imu, LaserScan, NavSatFix, NavSatStatus

from airsim_uav_control.airsim_rpc import CarRpcClient, GeoPoint, Quaternionr, Vector3r
from airsim_uav_control.geodesy import (
    local_ned_to_wgs84,
    normalize_coordinate_mode,
    wgs84_to_gcj02,
)

logging.getLogger("tornado.general").setLevel(logging.ERROR)


@dataclass
class PoseNed:
    x: float
    y: float
    z: float
    yaw: float


@dataclass
class CmdVel:
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0


def _clamp(value: float, min_value: float, max_value: float) -> float:
    return max(min_value, min(max_value, value))


def _is_finite(value: float) -> bool:
    return math.isfinite(value)


def _vector3_is_finite(vector: Vector3r) -> bool:
    return _is_finite(float(vector.x_val)) and _is_finite(float(vector.y_val)) and _is_finite(float(vector.z_val))


def _vector3_with_defaults(vector: Vector3r, default: float = 0.0) -> Vector3r:
    return Vector3r(
        x_val=float(vector.x_val) if _is_finite(float(vector.x_val)) else default,
        y_val=float(vector.y_val) if _is_finite(float(vector.y_val)) else default,
        z_val=float(vector.z_val) if _is_finite(float(vector.z_val)) else default,
    )


def _cmd_is_zero(cmd: CmdVel, tolerance: float = 1.0e-4) -> bool:
    return (
        abs(float(cmd.vx)) < tolerance
        and abs(float(cmd.vy)) < tolerance
        and abs(float(cmd.wz)) < tolerance
    )


def _normalized_quaternion(q: Quaternionr) -> Optional[Quaternionr]:
    x = float(q.x_val)
    y = float(q.y_val)
    z = float(q.z_val)
    w = float(q.w_val)
    if not all(_is_finite(component) for component in (x, y, z, w)):
        return None

    norm_sq = x * x + y * y + z * z + w * w
    if norm_sq <= 1.0e-12:
        return None

    inv_norm = 1.0 / math.sqrt(norm_sq)
    return Quaternionr(
        x_val=x * inv_norm,
        y_val=y * inv_norm,
        z_val=z * inv_norm,
        w_val=w * inv_norm,
    )


def _quat_to_yaw_ned(q: Quaternionr) -> float:
    siny_cosp = 2.0 * (q.w_val * q.z_val + q.x_val * q.y_val)
    cosy_cosp = 1.0 - 2.0 * (q.y_val * q.y_val + q.z_val * q.z_val)
    return math.atan2(siny_cosp, cosy_cosp)


def _yaw_ned_to_quat(yaw: float) -> Quaternionr:
    half = 0.5 * yaw
    return Quaternionr(x_val=0.0, y_val=0.0, z_val=math.sin(half), w_val=math.cos(half))


def _yaw_to_quat_ros(yaw: float) -> Quaternionr:
    half = 0.5 * yaw
    return Quaternionr(x_val=0.0, y_val=0.0, z_val=math.sin(half), w_val=math.cos(half))


class UgvAirSimBridge(Node):
    def __init__(self) -> None:
        super().__init__("ugv_airsim_bridge")

        self._declare_parameters()

        self.airsim_ip = str(self.get_parameter("airsim_ip").value)
        self.airsim_port = int(self.get_parameter("airsim_port").value)
        self.vehicle_name = str(self.get_parameter("vehicle_name").value)
        self.lidar_name = str(self.get_parameter("lidar_name").value)
        self.cmd_vel_topic = str(self.get_parameter("cmd_vel_topic").value)

        self.control_rate_hz = float(self.get_parameter("control_rate_hz").value)
        self.state_rate_hz = float(self.get_parameter("state_rate_hz").value)
        self.scan_rate_hz = float(self.get_parameter("scan_rate_hz").value)
        self.cmd_timeout_sec = float(self.get_parameter("cmd_timeout_sec").value)
        self.max_linear_speed = float(self.get_parameter("max_linear_speed").value)
        self.max_angular_speed = float(self.get_parameter("max_angular_speed").value)

        self.odom_frame_id = str(self.get_parameter("odom_frame_id").value)
        self.base_frame_id = str(self.get_parameter("base_frame_id").value)
        self.imu_frame_id = str(self.get_parameter("imu_frame_id").value)
        self.scan_frame_id = str(self.get_parameter("scan_frame_id").value)

        self.publish_scan = bool(self.get_parameter("publish_scan").value)
        self.publish_imu = bool(self.get_parameter("publish_imu").value)
        geodetic_output_mode = str(self.get_parameter("geodetic_output_mode").value)
        try:
            self.geodetic_output_mode = normalize_coordinate_mode(geodetic_output_mode)
        except ValueError:
            self.geodetic_output_mode = "gcj02"
            self.get_logger().warning(
                "Invalid geodetic_output_mode='%s', falling back to 'gcj02'."
                % geodetic_output_mode
            )

        self.scan_angle_min = float(self.get_parameter("scan_angle_min").value)
        self.scan_angle_max = float(self.get_parameter("scan_angle_max").value)
        self.scan_beams = int(self.get_parameter("scan_beams").value)
        self.scan_range_min = float(self.get_parameter("scan_range_min").value)
        self.scan_range_max = float(self.get_parameter("scan_range_max").value)
        self.scan_z_filter = float(self.get_parameter("scan_z_filter").value)

        self.ignore_collision = bool(self.get_parameter("ignore_collision").value)
        self._last_warn = 0.0
        self._last_data_warn = 0.0

        self.command_client = CarRpcClient(self.airsim_ip, self.airsim_port, timeout=3600)
        self.state_client = CarRpcClient(self.airsim_ip, self.airsim_port, timeout=3600)
        try:
            self.command_client.enable_api_control(True, self.vehicle_name)
        except Exception as exc:
            self._on_rpc_error(f"enable api control failed: {exc}")

        self.cmd_sub = self.create_subscription(Twist, self.cmd_vel_topic, self._cmd_cb, 20)
        self.odom_pub = self.create_publisher(Odometry, "/ugv/odom", 30)
        self.imu_pub = self.create_publisher(Imu, "/ugv/imu", 30)
        self.scan_pub = self.create_publisher(LaserScan, "/ugv/scan", 10)
        self.global_position_pub = self.create_publisher(
            NavSatFix, "/ugv/state/global_position", 10
        )
        self.battery_pub = self.create_publisher(BatteryState, "/ugv/state/battery", 10)
        self.basic_status_pub = self.create_publisher(
            DiagnosticArray, "/ugv/state/basic_status", 10
        )

        self._latest_cmd = CmdVel()
        self._last_cmd_time = self.get_clock().now()
        self._last_control_monotonic = time.monotonic()
        self._latest_pose_ned: Optional[PoseNed] = None
        self._home_geo_point: Optional[GeoPoint] = None

        self.create_timer(1.0 / max(self.state_rate_hz, 1.0), self._state_loop)
        self.create_timer(1.0 / max(self.control_rate_hz, 1.0), self._control_loop)
        if self.publish_scan:
            self.create_timer(1.0 / max(self.scan_rate_hz, 1.0), self._scan_loop)

        self.get_logger().info(
            f"AirSim UGV bridge started for {self.vehicle_name} @ {self.airsim_ip}:{self.airsim_port}"
        )

    def destroy_node(self) -> bool:
        try:
            self.command_client.close()
            self.state_client.close()
        except Exception:
            pass
        return super().destroy_node()

    def _declare_parameters(self) -> None:
        self.declare_parameter("airsim_ip", "127.0.0.1")
        self.declare_parameter("airsim_port", 41451)
        self.declare_parameter("vehicle_name", "Car1")
        self.declare_parameter("lidar_name", "Lidar1")
        self.declare_parameter("cmd_vel_topic", "/ugv/cmd_vel")

        self.declare_parameter("control_rate_hz", 40.0)
        self.declare_parameter("state_rate_hz", 40.0)
        self.declare_parameter("scan_rate_hz", 10.0)
        self.declare_parameter("cmd_timeout_sec", 0.4)
        self.declare_parameter("max_linear_speed", 1.2)
        self.declare_parameter("max_angular_speed", 1.5)

        self.declare_parameter("odom_frame_id", "ugv_odom")
        self.declare_parameter("base_frame_id", "ugv_base_footprint")
        self.declare_parameter("imu_frame_id", "ugv_imu_link")
        self.declare_parameter("scan_frame_id", "ugv_laser")

        self.declare_parameter("publish_scan", True)
        self.declare_parameter("publish_imu", True)
        self.declare_parameter("geodetic_output_mode", "gcj02")

        self.declare_parameter("scan_angle_min", -math.pi)
        self.declare_parameter("scan_angle_max", math.pi)
        # Match the doco_ugv LSLiDAR-facing defaults closely so Nav2 / SLAM in
        # AirSim sees the same topic/frame/range shape as the real robot.
        self.declare_parameter("scan_beams", 530)
        self.declare_parameter("scan_range_min", 0.30)
        self.declare_parameter("scan_range_max", 100.0)
        self.declare_parameter("scan_z_filter", 0.3)

        self.declare_parameter("ignore_collision", False)

    def _cmd_cb(self, msg: Twist) -> None:
        self._latest_cmd = CmdVel(
            vx=_clamp(float(msg.linear.x), -self.max_linear_speed, self.max_linear_speed),
            vy=_clamp(float(msg.linear.y), -self.max_linear_speed, self.max_linear_speed),
            wz=_clamp(float(msg.angular.z), -self.max_angular_speed, self.max_angular_speed),
        )
        self._last_cmd_time = self.get_clock().now()

    def _get_active_cmd(self) -> CmdVel:
        age = (self.get_clock().now() - self._last_cmd_time).nanoseconds * 1e-9
        return self._latest_cmd if age <= self.cmd_timeout_sec else CmdVel()

    def _state_loop(self) -> None:
        try:
            state = self.state_client.get_car_state(self.vehicle_name)
        except Exception as exc:
            self._on_rpc_error(f"state loop failed: {exc}")
            return

        kinematics = state.kinematics_estimated
        orientation = _normalized_quaternion(kinematics.orientation)
        if orientation is None:
            self._warn_data_issue("state loop received invalid orientation from AirSim; dropping frame")
            return

        pos = kinematics.position
        if not _vector3_is_finite(pos):
            self._warn_data_issue("state loop received invalid position from AirSim; dropping frame")
            return

        lv = kinematics.linear_velocity
        if not _vector3_is_finite(lv):
            # AirSim can momentarily return NaN/inf velocity after pose updates.
            self._warn_data_issue("state loop received invalid linear velocity from AirSim; zeroing velocity for this frame")
            lv = _vector3_with_defaults(lv, default=0.0)

        av = kinematics.angular_velocity
        if not _vector3_is_finite(av):
            self._warn_data_issue("state loop received invalid angular velocity from AirSim; zeroing velocity for this frame")
            av = _vector3_with_defaults(av, default=0.0)

        yaw_ned = _quat_to_yaw_ned(orientation)
        if not _is_finite(yaw_ned):
            self._warn_data_issue("state loop received invalid yaw from AirSim; dropping frame")
            return

        la = kinematics.linear_acceleration
        if not _vector3_is_finite(la):
            self._warn_data_issue(
                "state loop received invalid linear acceleration from AirSim; zeroing acceleration for this frame"
            )
            la = _vector3_with_defaults(la, default=0.0)

        active_cmd = self._get_active_cmd()
        has_active_cmd = not _cmd_is_zero(active_cmd)
        if self._latest_pose_ned is None or not has_active_cmd:
            self._latest_pose_ned = PoseNed(
                x=float(pos.x_val),
                y=float(pos.y_val),
                z=float(pos.z_val),
                yaw=float(yaw_ned),
            )

        pose_ned = self._latest_pose_ned

        stamp = self.get_clock().now().to_msg()

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame_id
        odom.child_frame_id = self.base_frame_id

        # Convert NED -> ROS (NWU): x stays, y/z sign flipped.
        odom.pose.pose.position.x = float(pose_ned.x)
        odom.pose.pose.position.y = float(-pose_ned.y)
        odom.pose.pose.position.z = float(-pose_ned.z)

        yaw_ros = -pose_ned.yaw
        q_ros = _yaw_to_quat_ros(yaw_ros)
        odom.pose.pose.orientation.x = q_ros.x_val
        odom.pose.pose.orientation.y = q_ros.y_val
        odom.pose.pose.orientation.z = q_ros.z_val
        odom.pose.pose.orientation.w = q_ros.w_val

        if has_active_cmd:
            linear_x = float(active_cmd.vx)
            linear_y = float(active_cmd.vy)
            linear_z = 0.0
            angular_x = 0.0
            angular_y = 0.0
            angular_z = float(active_cmd.wz)
            speed_mps = math.hypot(linear_x, linear_y)
        else:
            linear_x = float(lv.x_val)
            linear_y = float(-lv.y_val)
            linear_z = float(-lv.z_val)
            angular_x = float(av.x_val)
            angular_y = float(-av.y_val)
            angular_z = float(-av.z_val)
            speed_mps = float(state.speed)
            if not _is_finite(speed_mps):
                speed_mps = math.hypot(linear_x, linear_y)

        odom.twist.twist.linear.x = linear_x
        odom.twist.twist.linear.y = linear_y
        odom.twist.twist.linear.z = linear_z
        odom.twist.twist.angular.x = angular_x
        odom.twist.twist.angular.y = angular_y
        odom.twist.twist.angular.z = angular_z

        self.odom_pub.publish(odom)

        global_position_msg = self._build_global_position_msg(
            Vector3r(x_val=float(pose_ned.x), y_val=float(pose_ned.y), z_val=float(pose_ned.z)),
            stamp,
        )
        if global_position_msg is not None:
            self.global_position_pub.publish(global_position_msg)

        battery_msg = self._build_battery_msg(state, stamp)
        self.battery_pub.publish(battery_msg)
        self.basic_status_pub.publish(
            self._build_basic_status_msg(state, battery_msg, stamp, global_position_msg, speed_mps)
        )

        if self.publish_imu:
            imu = Imu()
            imu.header.stamp = stamp
            imu.header.frame_id = self.imu_frame_id

            imu.orientation.x = q_ros.x_val
            imu.orientation.y = q_ros.y_val
            imu.orientation.z = q_ros.z_val
            imu.orientation.w = q_ros.w_val

            imu.angular_velocity.x = angular_x
            imu.angular_velocity.y = angular_y
            imu.angular_velocity.z = angular_z

            imu.linear_acceleration.x = float(la.x_val)
            imu.linear_acceleration.y = float(-la.y_val)
            imu.linear_acceleration.z = float(-la.z_val)

            imu.orientation_covariance[0] = 1e-3
            imu.orientation_covariance[4] = 1e-3
            imu.orientation_covariance[8] = 1e-2
            imu.angular_velocity_covariance[0] = 1e-2
            imu.angular_velocity_covariance[4] = 1e-2
            imu.angular_velocity_covariance[8] = 1e-2
            imu.linear_acceleration_covariance[0] = 1e-1
            imu.linear_acceleration_covariance[4] = 1e-1
            imu.linear_acceleration_covariance[8] = 1e-1

            self.imu_pub.publish(imu)

    def _control_loop(self) -> None:
        if self._latest_pose_ned is None:
            return

        now_monotonic = time.monotonic()
        dt = now_monotonic - self._last_control_monotonic
        self._last_control_monotonic = now_monotonic
        dt = _clamp(dt, 0.0, 0.05)

        cmd = self._get_active_cmd()

        # Leave the vehicle untouched when there is no ROS velocity command.
        # This allows external AirSim car-control commands to drive the vehicle
        # without being overridden by the pose-based bridge loop.
        if _cmd_is_zero(cmd):
            return

        # ROS body frame uses +y to the left; AirSim body uses +y to the right in NED.
        vx_body_ned = cmd.vx
        vy_body_ned = -cmd.vy
        wz_ned = -cmd.wz

        pose = self._latest_pose_ned
        cos_yaw = math.cos(pose.yaw)
        sin_yaw = math.sin(pose.yaw)

        vx_ned = vx_body_ned * cos_yaw - vy_body_ned * sin_yaw
        vy_ned = vx_body_ned * sin_yaw + vy_body_ned * cos_yaw

        new_pose = PoseNed(
            x=pose.x + vx_ned * dt,
            y=pose.y + vy_ned * dt,
            z=pose.z,
            yaw=pose.yaw + wz_ned * dt,
        )

        try:
            self.command_client.sim_set_vehicle_pose(
                position=Vector3r(x_val=new_pose.x, y_val=new_pose.y, z_val=new_pose.z),
                orientation=_yaw_ned_to_quat(new_pose.yaw),
                ignore_collision=self.ignore_collision,
                vehicle_name=self.vehicle_name,
            )
            self._latest_pose_ned = new_pose
        except Exception as exc:
            self._on_rpc_error(f"control loop failed: {exc}")

    def _scan_loop(self) -> None:
        try:
            lidar = self.state_client.get_lidar_data(self.lidar_name, self.vehicle_name)
        except Exception as exc:
            self._on_rpc_error(f"scan loop failed: {exc}")
            return

        angle_min = self.scan_angle_min
        angle_max = self.scan_angle_max
        beam_count = max(self.scan_beams, 2)
        angle_increment = (angle_max - angle_min) / float(beam_count - 1)

        ranges = [math.inf] * beam_count
        cloud = lidar.point_cloud

        for i in range(0, len(cloud) - 2, 3):
            x = float(cloud[i])
            y = float(-cloud[i + 1])
            z = float(-cloud[i + 2])

            if not (_is_finite(x) and _is_finite(y) and _is_finite(z)):
                continue

            if abs(z) > self.scan_z_filter:
                continue

            dist = math.hypot(x, y)
            if dist < self.scan_range_min or dist > self.scan_range_max:
                continue

            angle = math.atan2(y, x)
            if angle < angle_min or angle > angle_max:
                continue

            idx = int((angle - angle_min) / angle_increment)
            if idx < 0 or idx >= beam_count:
                continue
            if dist < ranges[idx]:
                ranges[idx] = dist

        scan_msg = LaserScan()
        scan_msg.header.stamp = self.get_clock().now().to_msg()
        scan_msg.header.frame_id = self.scan_frame_id
        scan_msg.angle_min = float(angle_min)
        scan_msg.angle_max = float(angle_max)
        scan_msg.angle_increment = float(angle_increment)
        scan_msg.time_increment = float(1.0 / max(self.scan_rate_hz * beam_count, 1.0))
        scan_msg.scan_time = float(1.0 / max(self.scan_rate_hz, 1.0))
        scan_msg.range_min = float(self.scan_range_min)
        scan_msg.range_max = float(self.scan_range_max)
        scan_msg.ranges = ranges

        self.scan_pub.publish(scan_msg)

    def _build_battery_msg(self, state, stamp) -> BatteryState:
        msg = BatteryState()
        msg.header.stamp = stamp
        msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_UNKNOWN
        msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_UNKNOWN
        msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_UNKNOWN
        msg.present = True

        msg.voltage = float(state.battery_voltage)
        msg.current = float(state.battery_current)
        msg.charge = math.nan
        msg.capacity = math.nan
        msg.design_capacity = math.nan
        msg.percentage = float(state.battery_percentage)
        return msg

    def _build_global_position_msg(self, position, stamp) -> Optional[NavSatFix]:
        home_geo_point = self._resolve_home_geo_point()
        if home_geo_point is None:
            return None

        latitude_deg, longitude_deg, altitude_m = local_ned_to_wgs84(
            origin_lat_deg=float(home_geo_point.latitude),
            origin_lon_deg=float(home_geo_point.longitude),
            origin_alt_m=float(home_geo_point.altitude),
            north_m=float(position.x_val),
            east_m=float(position.y_val),
            down_m=float(position.z_val),
        )
        if self.geodetic_output_mode == "gcj02":
            latitude_deg, longitude_deg = wgs84_to_gcj02(latitude_deg, longitude_deg)

        msg = NavSatFix()
        msg.header.stamp = stamp
        msg.header.frame_id = "earth"
        msg.status.status = NavSatStatus.STATUS_FIX
        msg.status.service = NavSatStatus.SERVICE_GPS
        msg.latitude = float(latitude_deg)
        msg.longitude = float(longitude_deg)
        msg.altitude = float(altitude_m)
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
        return msg

    def _resolve_home_geo_point(self) -> Optional[GeoPoint]:
        if self._home_geo_point is not None:
            return self._home_geo_point

        try:
            self._home_geo_point = self.state_client.get_home_geo_point(self.vehicle_name)
        except Exception as exc:
            self._on_rpc_error(f"resolve home geo point failed: {exc}")
            return None
        return self._home_geo_point

    def _build_basic_status_msg(
        self,
        state,
        battery: BatteryState,
        stamp,
        global_position: Optional[NavSatFix],
        speed_mps: float,
    ) -> DiagnosticArray:
        status_msg = DiagnosticStatus()
        status_msg.level = DiagnosticStatus.OK
        status_msg.name = "ugv/basic_status"
        status_msg.hardware_id = self.vehicle_name
        status_msg.message = "UGV state stream is live"
        status_msg.values = [
            KeyValue(key="vehicle_name", value=self.vehicle_name),
            KeyValue(key="speed_mps", value=str(float(speed_mps))),
            KeyValue(key="gear", value=str(int(state.gear))),
            KeyValue(key="rpm", value=str(float(state.rpm))),
            KeyValue(key="maxrpm", value=str(float(state.maxrpm))),
            KeyValue(key="handbrake", value=str(bool(state.handbrake)).lower()),
            KeyValue(key="battery_percentage", value=str(float(battery.percentage))),
            KeyValue(key="battery_voltage", value=str(float(battery.voltage))),
            KeyValue(key="battery_current", value=str(float(battery.current))),
            KeyValue(key="gps_coordinate_mode", value=self.geodetic_output_mode),
        ]
        if global_position is not None:
            status_msg.values.extend(
                [
                    KeyValue(key="gps_latitude_deg", value=str(float(global_position.latitude))),
                    KeyValue(
                        key="gps_longitude_deg",
                        value=str(float(global_position.longitude)),
                    ),
                    KeyValue(key="gps_altitude_m", value=str(float(global_position.altitude))),
                ]
            )
        for key in sorted(state.extra_fields):
            status_msg.values.append(
                KeyValue(key=f"extra.{key}", value=state.extra_fields[key])
            )

        msg = DiagnosticArray()
        msg.header.stamp = stamp
        msg.status = [status_msg]
        return msg

    def _on_rpc_error(self, message: str) -> None:
        now = time.monotonic()
        if now - self._last_warn > 2.0:
            self._last_warn = now
            self.get_logger().warning(message)
        try:
            self.command_client.reconnect()
        except Exception:
            pass
        try:
            self.state_client.reconnect()
        except Exception:
            pass
        try:
            self.command_client.enable_api_control(True, self.vehicle_name)
        except Exception:
            pass

    def _warn_data_issue(self, message: str) -> None:
        now = time.monotonic()
        if now - self._last_data_warn > 2.0:
            self._last_data_warn = now
            self.get_logger().warning(message)


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = UgvAirSimBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
