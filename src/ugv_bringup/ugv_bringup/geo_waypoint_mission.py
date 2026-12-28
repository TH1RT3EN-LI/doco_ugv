from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from typing import Optional

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import NavSatFix
from tf2_ros import Buffer, TransformException, TransformListener

from airsim_uav_control.geodesy import normalize_coordinate_mode
from airsim_uav_interfaces.msg import GeoWaypointMission
from ugv_bringup.geo_navigation import (
    heading_deg_to_map_yaw_rad,
    resolve_goal_from_geo_target,
)
from ugv_bringup.pose_math import normalize_angle
from ugv_bringup_interfaces.srv import GoToPose


@dataclass
class PlanarPose:
    x: float
    y: float
    yaw: float


class GeoWaypointMissionNode(Node):
    def __init__(self) -> None:
        super().__init__("geo_waypoint_mission")

        self.mission_topic = str(
            self.declare_parameter("mission_topic", "/ugv/cmd/waypoint_mission_geo").value
        )
        self.global_position_topic = str(
            self.declare_parameter(
                "global_position_topic", "/ugv/state/global_position"
            ).value
        )
        self.mission_status_topic = str(
            self.declare_parameter(
                "mission_status_topic", "/ugv/state/mission_status"
            ).value
        )
        self.goal_service_name = str(
            self.declare_parameter(
                "goal_service_name", "/ugv/navigation/go_to_pose"
            ).value
        )
        self.map_frame = str(self.declare_parameter("map_frame", "ugv_map").value)
        self.base_frame = str(
            self.declare_parameter("base_frame", "ugv_base_footprint").value
        )
        self.transform_timeout_sec = max(
            0.0, float(self.declare_parameter("transform_timeout_sec", 0.3).value)
        )
        self.service_wait_timeout_sec = max(
            0.1, float(self.declare_parameter("service_wait_timeout_sec", 5.0).value)
        )
        self.resolve_context_timeout_sec = max(
            0.1, float(self.declare_parameter("resolve_context_timeout_sec", 5.0).value)
        )
        self.xy_goal_tolerance = max(
            0.01, float(self.declare_parameter("xy_goal_tolerance", 0.08).value)
        )
        self.yaw_goal_tolerance = max(
            0.01, float(self.declare_parameter("yaw_goal_tolerance", 0.10).value)
        )
        status_rate_hz = max(
            0.2, float(self.declare_parameter("status_rate_hz", 2.0).value)
        )
        coordinate_mode = str(self.declare_parameter("coordinate_mode", "gcj02").value)
        try:
            self.coordinate_mode = normalize_coordinate_mode(coordinate_mode)
        except ValueError:
            self.coordinate_mode = "gcj02"
            self.get_logger().warning(
                "Invalid coordinate_mode='%s', falling back to 'gcj02'."
                % coordinate_mode
            )

        self.goal_client = self.create_client(GoToPose, self.goal_service_name)
        self.status_publisher = self.create_publisher(
            DiagnosticArray, self.mission_status_topic, 10
        )
        self.create_subscription(
            GeoWaypointMission, self.mission_topic, self._mission_cb, 10
        )
        self.create_subscription(
            NavSatFix, self.global_position_topic, self._global_position_cb, 10
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(1.0 / status_rate_hz, self._publish_status)

        self._state_lock = threading.Lock()
        self._latest_global_position: Optional[NavSatFix] = None
        self._mission_generation = 0
        self._status: dict[str, str] = self._default_status()

        self.get_logger().info(
            "geo_waypoint_mission ready: mission_topic=%s, goal_service=%s, global_position_topic=%s, coordinate_mode=%s"
            % (
                self.mission_topic,
                self.goal_service_name,
                self.global_position_topic,
                self.coordinate_mode,
            )
        )

    def _default_status(self) -> dict[str, str]:
        return {
            "mission_id": "",
            "state": "idle",
            "arrived": "false",
            "message": "waiting for geo waypoint mission",
            "coordinate_mode": self.coordinate_mode,
            "total_waypoints": "0",
            "current_waypoint_index": "0",
            "distance_remaining_m": "",
            "heading_error_rad": "",
            "goal_x": "",
            "goal_y": "",
            "goal_yaw": "",
            "current_latitude_deg": "",
            "current_longitude_deg": "",
        }

    def _mission_cb(self, msg: GeoWaypointMission) -> None:
        mission_id = msg.mission_id.strip()
        if not mission_id:
            mission_id = f"ugv_geo_{self.get_clock().now().nanoseconds}"

        waypoints = list(msg.waypoints)
        if not waypoints:
            self._set_status(
                mission_id=mission_id,
                state="failed",
                arrived="false",
                message="Rejected empty geo waypoint mission.",
                total_waypoints="0",
                current_waypoint_index="0",
            )
            self.get_logger().warning("Rejected empty geo waypoint mission: %s" % mission_id)
            return

        with self._state_lock:
            self._mission_generation += 1
            generation = self._mission_generation

        self._set_status_if_current(
            generation,
            mission_id=mission_id,
            state="accepted",
            arrived="false",
            message="Accepted geo waypoint mission.",
            total_waypoints=str(len(waypoints)),
            current_waypoint_index="0",
            distance_remaining_m="",
            heading_error_rad="",
            goal_x="",
            goal_y="",
            goal_yaw="",
        )

        worker = threading.Thread(
            target=self._run_mission,
            args=(generation, mission_id, waypoints),
            daemon=True,
        )
        worker.start()

    def _global_position_cb(self, msg: NavSatFix) -> None:
        with self._state_lock:
            self._latest_global_position = msg

    def _publish_status(self) -> None:
        with self._state_lock:
            snapshot = dict(self._status)

        status_msg = DiagnosticStatus()
        state = snapshot.get("state", "idle")
        if state in {"failed"}:
            status_msg.level = DiagnosticStatus.ERROR
        elif state in {"accepted", "dispatching", "navigating", "holding"}:
            status_msg.level = DiagnosticStatus.WARN
        else:
            status_msg.level = DiagnosticStatus.OK
        status_msg.name = "ugv/mission_status"
        status_msg.hardware_id = "ugv"
        status_msg.message = snapshot.get("message", "")
        status_msg.values = [
            KeyValue(key="mission_id", value=snapshot.get("mission_id", "")),
            KeyValue(key="state", value=state),
            KeyValue(key="arrived", value=snapshot.get("arrived", "false")),
            KeyValue(
                key="coordinate_mode", value=snapshot.get("coordinate_mode", self.coordinate_mode)
            ),
            KeyValue(key="total_waypoints", value=snapshot.get("total_waypoints", "0")),
            KeyValue(
                key="current_waypoint_index",
                value=snapshot.get("current_waypoint_index", "0"),
            ),
        ]

        for key in [
            "distance_remaining_m",
            "heading_error_rad",
            "goal_x",
            "goal_y",
            "goal_yaw",
            "current_latitude_deg",
            "current_longitude_deg",
        ]:
            value = snapshot.get(key, "")
            if value != "":
                status_msg.values.append(KeyValue(key=key, value=value))

        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.status = [status_msg]
        self.status_publisher.publish(msg)

    def _run_mission(
        self,
        generation: int,
        mission_id: str,
        waypoints: list,
    ) -> None:
        for waypoint_index, waypoint in enumerate(waypoints, start=1):
            if not self._is_current_mission(generation):
                return

            resolved = self._resolve_goal_context(generation, waypoint)
            if resolved is None:
                return
            current_pose, current_navsat, goal_x, goal_y, goal_yaw = resolved

            self._set_status_if_current(
                generation,
                mission_id=mission_id,
                state="dispatching",
                arrived="false",
                message=(
                    "Dispatching waypoint %d/%d to online navigation."
                    % (waypoint_index, len(waypoints))
                ),
                total_waypoints=str(len(waypoints)),
                current_waypoint_index=str(waypoint_index),
                goal_x=str(goal_x),
                goal_y=str(goal_y),
                goal_yaw=str(goal_yaw),
                current_latitude_deg=str(float(current_navsat.latitude)),
                current_longitude_deg=str(float(current_navsat.longitude)),
            )

            accepted, response_message = self._dispatch_goal(
                generation=generation,
                goal_x=goal_x,
                goal_y=goal_y,
                goal_yaw=goal_yaw,
            )
            if not accepted:
                self._set_status_if_current(
                    generation,
                    mission_id=mission_id,
                    state="failed",
                    arrived="false",
                    message=response_message,
                    current_waypoint_index=str(waypoint_index),
                )
                return

            self._set_status_if_current(
                generation,
                mission_id=mission_id,
                state="navigating",
                arrived="false",
                message=response_message,
                current_waypoint_index=str(waypoint_index),
            )

            arrived, wait_message = self._wait_for_waypoint(
                generation=generation,
                goal_x=goal_x,
                goal_y=goal_y,
                goal_yaw=goal_yaw,
                use_yaw=bool(waypoint.use_yaw),
                timeout_sec=float(waypoint.timeout_sec),
            )
            if not arrived:
                self._set_status_if_current(
                    generation,
                    mission_id=mission_id,
                    state="failed",
                    arrived="false",
                    message=wait_message,
                    current_waypoint_index=str(waypoint_index),
                )
                return

            self._set_status_if_current(
                generation,
                mission_id=mission_id,
                state="holding",
                arrived="false",
                message=(
                    "Reached waypoint %d/%d, holding."
                    % (waypoint_index, len(waypoints))
                ),
                current_waypoint_index=str(waypoint_index),
                distance_remaining_m="0.0",
            )
            if not self._hold_waypoint(generation, float(waypoint.hold_time_sec)):
                return

        self._set_status_if_current(
            generation,
            mission_id=mission_id,
            state="completed",
            arrived="true",
            message="Geo waypoint mission completed.",
            current_waypoint_index=str(len(waypoints)),
            distance_remaining_m="0.0",
            heading_error_rad="0.0",
        )

    def _resolve_goal_context(
        self,
        generation: int,
        waypoint,
    ) -> Optional[tuple[PlanarPose, NavSatFix, float, float, float]]:
        deadline = time.monotonic() + self.resolve_context_timeout_sec
        while self._is_current_mission(generation):
            current_pose = self._lookup_current_pose()
            current_navsat = self._latest_global_position_snapshot()
            if current_pose is not None and current_navsat is not None:
                goal_x, goal_y = resolve_goal_from_geo_target(
                    current_x=current_pose.x,
                    current_y=current_pose.y,
                    current_lat_deg=float(current_navsat.latitude),
                    current_lon_deg=float(current_navsat.longitude),
                    target_lat_deg=float(waypoint.latitude),
                    target_lon_deg=float(waypoint.longitude),
                    coordinate_mode=self.coordinate_mode,
                )
                goal_yaw = (
                    heading_deg_to_map_yaw_rad(float(waypoint.yaw_deg))
                    if bool(waypoint.use_yaw)
                    else current_pose.yaw
                )
                return current_pose, current_navsat, goal_x, goal_y, goal_yaw

            if time.monotonic() >= deadline:
                self._set_status_if_current(
                    generation,
                    state="failed",
                    arrived="false",
                    message=(
                        "Current UGV pose or global position is unavailable; cannot resolve geo goal."
                    ),
                )
                return None
            time.sleep(0.1)
        return None

    def _dispatch_goal(
        self,
        *,
        generation: int,
        goal_x: float,
        goal_y: float,
        goal_yaw: float,
    ) -> tuple[bool, str]:
        deadline = time.monotonic() + self.service_wait_timeout_sec
        while not self.goal_client.service_is_ready():
            if not self._is_current_mission(generation):
                return False, "Geo waypoint mission was preempted."
            if time.monotonic() >= deadline:
                return (
                    False,
                    f"{self.goal_service_name} is unavailable; online navigation is not ready.",
                )
            self.goal_client.wait_for_service(timeout_sec=0.2)

        request = GoToPose.Request()
        request.x = float(goal_x)
        request.y = float(goal_y)
        request.yaw = float(goal_yaw)
        future = self.goal_client.call_async(request)
        while not future.done():
            if not self._is_current_mission(generation):
                return False, "Geo waypoint mission was preempted."
            time.sleep(0.05)

        try:
            response = future.result()
        except Exception as exc:
            return False, f"Failed to dispatch goal via {self.goal_service_name}: {exc}"
        if response is None:
            return False, f"{self.goal_service_name} returned no response."
        if not response.success:
            return False, str(response.message)
        return True, str(response.message)

    def _wait_for_waypoint(
        self,
        *,
        generation: int,
        goal_x: float,
        goal_y: float,
        goal_yaw: float,
        use_yaw: bool,
        timeout_sec: float,
    ) -> tuple[bool, str]:
        start_time = time.monotonic()
        while self._is_current_mission(generation):
            current_pose = self._lookup_current_pose()
            if current_pose is None:
                if timeout_sec > 0.0 and time.monotonic() - start_time > timeout_sec:
                    return False, "Timed out while waiting for UGV pose during navigation."
                time.sleep(0.1)
                continue

            distance_remaining = math.hypot(goal_x - current_pose.x, goal_y - current_pose.y)
            heading_error = normalize_angle(goal_yaw - current_pose.yaw)
            self._set_status_if_current(
                generation,
                distance_remaining_m=str(distance_remaining),
                heading_error_rad=str(heading_error),
            )

            heading_ok = (not use_yaw) or abs(heading_error) <= self.yaw_goal_tolerance
            if distance_remaining <= self.xy_goal_tolerance and heading_ok:
                return True, "UGV reached geo waypoint."

            if timeout_sec > 0.0 and time.monotonic() - start_time > timeout_sec:
                return (
                    False,
                    "Timed out while waiting for online navigation to reach the geo waypoint.",
                )
            time.sleep(0.1)
        return False, "Geo waypoint mission was preempted."

    def _hold_waypoint(self, generation: int, hold_time_sec: float) -> bool:
        remaining = max(0.0, hold_time_sec)
        while remaining > 0.0:
            if not self._is_current_mission(generation):
                return False
            sleep_sec = min(0.1, remaining)
            time.sleep(sleep_sec)
            remaining -= sleep_sec
        return True

    def _lookup_current_pose(self) -> Optional[PlanarPose]:
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.base_frame,
                Time(),
                timeout=Duration(seconds=self.transform_timeout_sec),
            )
        except TransformException:
            return None

        translation = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z),
        )
        return PlanarPose(
            x=float(translation.x),
            y=float(translation.y),
            yaw=float(yaw),
        )

    def _latest_global_position_snapshot(self) -> Optional[NavSatFix]:
        with self._state_lock:
            return self._latest_global_position

    def _is_current_mission(self, generation: int) -> bool:
        with self._state_lock:
            return generation == self._mission_generation

    def _set_status(self, **fields: str) -> None:
        with self._state_lock:
            self._status.update({key: str(value) for key, value in fields.items()})

    def _set_status_if_current(self, generation: int, **fields: str) -> None:
        with self._state_lock:
            if generation != self._mission_generation:
                return
            self._status.update({key: str(value) for key, value in fields.items()})


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = GeoWaypointMissionNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
