from __future__ import annotations

import math
import time
from typing import Optional

import rclpy
from nav_msgs.msg import MapMetaData, OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def _is_finite(value: float) -> bool:
    return math.isfinite(value)


def _is_valid_unit_quaternion(x: float, y: float, z: float, w: float) -> bool:
    if not all(_is_finite(component) for component in (x, y, z, w)):
        return False
    norm_sq = x * x + y * y + z * z + w * w
    return abs(norm_sq - 1.0) < 1.0e-4


class MapSanitizer(Node):
    def __init__(self) -> None:
        super().__init__("map_sanitizer")

        self.declare_parameter("input_map_topic", "/map")
        self.declare_parameter("output_map_topic", "/ugv/map_sanitized")
        self.declare_parameter("output_map_metadata_topic", "/ugv/map_sanitized_metadata")
        self.declare_parameter("map_frame", "ugv_map")

        input_map_topic = str(self.get_parameter("input_map_topic").value)
        output_map_topic = str(self.get_parameter("output_map_topic").value)
        output_map_metadata_topic = str(self.get_parameter("output_map_metadata_topic").value)
        self._map_frame = str(self.get_parameter("map_frame").value)

        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

        self._map_pub = self.create_publisher(OccupancyGrid, output_map_topic, qos)
        self._map_metadata_pub = self.create_publisher(
            MapMetaData, output_map_metadata_topic, qos
        )
        self._map_sub = self.create_subscription(
            OccupancyGrid,
            input_map_topic,
            self._map_callback,
            qos,
        )

        self._last_warn_time = 0.0

        self.get_logger().info(
            "map_sanitizer started: input=%s output=%s metadata=%s frame=%s"
            % (input_map_topic, output_map_topic, output_map_metadata_topic, self._map_frame)
        )

    def _map_callback(self, msg: OccupancyGrid) -> None:
        if not msg.header.frame_id:
            self._warn("map header.frame_id empty; forcing configured map frame")

        width = int(msg.info.width)
        height = int(msg.info.height)
        if width <= 0 or height <= 0:
            self._warn("dropping empty map from slam_toolbox")
            return

        if not _is_finite(float(msg.info.resolution)) or float(msg.info.resolution) <= 0.0:
            self._warn("dropping map with invalid resolution")
            return

        expected_cells = width * height
        if len(msg.data) != expected_cells:
            self._warn(
                "dropping map with invalid data size: width=%d height=%d len(data)=%d"
                % (width, height, len(msg.data))
            )
            return

        sanitized = OccupancyGrid()
        sanitized.header = msg.header
        sanitized.header.frame_id = msg.header.frame_id or self._map_frame
        sanitized.info = msg.info
        sanitized.data = list(msg.data)

        origin = sanitized.info.origin
        if not _is_finite(float(origin.position.x)):
            origin.position.x = 0.0
        if not _is_finite(float(origin.position.y)):
            origin.position.y = 0.0
        if not _is_finite(float(origin.position.z)):
            origin.position.z = 0.0

        if not _is_valid_unit_quaternion(
            float(origin.orientation.x),
            float(origin.orientation.y),
            float(origin.orientation.z),
            float(origin.orientation.w),
        ):
            self._warn("map origin quaternion invalid; forcing identity orientation")
            origin.orientation.x = 0.0
            origin.orientation.y = 0.0
            origin.orientation.z = 0.0
            origin.orientation.w = 1.0

        self._map_pub.publish(sanitized)
        self._map_metadata_pub.publish(sanitized.info)

    def _warn(self, message: str) -> None:
        now = time.monotonic()
        if now - self._last_warn_time > 2.0:
            self._last_warn_time = now
            self.get_logger().warning(message)


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = MapSanitizer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
