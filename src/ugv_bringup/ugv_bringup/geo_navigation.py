from __future__ import annotations

import math

from airsim_uav_control.geodesy import (
    gcj02_to_wgs84,
    geodetic_delta_meters,
    normalize_coordinate_mode,
)
from ugv_bringup.pose_math import normalize_angle


def heading_deg_to_map_yaw_rad(heading_deg: float) -> float:
    return normalize_angle(-math.radians(float(heading_deg)))


def resolve_goal_from_geo_target(
    *,
    current_x: float,
    current_y: float,
    current_lat_deg: float,
    current_lon_deg: float,
    target_lat_deg: float,
    target_lon_deg: float,
    coordinate_mode: str,
) -> tuple[float, float]:
    normalized_mode = normalize_coordinate_mode(coordinate_mode)
    source_lat, source_lon = float(current_lat_deg), float(current_lon_deg)
    goal_lat, goal_lon = float(target_lat_deg), float(target_lon_deg)

    if normalized_mode == "gcj02":
        source_lat, source_lon = gcj02_to_wgs84(source_lat, source_lon)
        goal_lat, goal_lon = gcj02_to_wgs84(goal_lat, goal_lon)

    north_m, east_m = geodetic_delta_meters(
        origin_lat_deg=source_lat,
        origin_lon_deg=source_lon,
        target_lat_deg=goal_lat,
        target_lon_deg=goal_lon,
    )
    return float(current_x + north_m), float(current_y - east_m)
