import math

from airsim_uav_control.geodesy import geodetic_delta_meters, wgs84_to_gcj02
from ugv_bringup.geo_navigation import (
    heading_deg_to_map_yaw_rad,
    resolve_goal_from_geo_target,
)


def test_resolve_goal_from_geo_target_uses_north_and_west_axes_for_wgs84():
    current_lat = 40.00292
    current_lon = 116.33836
    target_lat = 40.00302
    target_lon = 116.33846

    north_m, east_m = geodetic_delta_meters(
        origin_lat_deg=current_lat,
        origin_lon_deg=current_lon,
        target_lat_deg=target_lat,
        target_lon_deg=target_lon,
    )
    goal_x, goal_y = resolve_goal_from_geo_target(
        current_x=12.0,
        current_y=-3.0,
        current_lat_deg=current_lat,
        current_lon_deg=current_lon,
        target_lat_deg=target_lat,
        target_lon_deg=target_lon,
        coordinate_mode="wgs84",
    )

    assert math.isclose(goal_x, 12.0 + north_m, abs_tol=1.0e-6)
    assert math.isclose(goal_y, -3.0 - east_m, abs_tol=1.0e-6)


def test_resolve_goal_from_geo_target_accepts_gcj02_inputs():
    current_lat_wgs = 40.00292
    current_lon_wgs = 116.33836
    target_lat_wgs = 40.00302
    target_lon_wgs = 116.33846
    current_lat_gcj, current_lon_gcj = wgs84_to_gcj02(current_lat_wgs, current_lon_wgs)
    target_lat_gcj, target_lon_gcj = wgs84_to_gcj02(target_lat_wgs, target_lon_wgs)

    north_m, east_m = geodetic_delta_meters(
        origin_lat_deg=current_lat_wgs,
        origin_lon_deg=current_lon_wgs,
        target_lat_deg=target_lat_wgs,
        target_lon_deg=target_lon_wgs,
    )
    goal_x, goal_y = resolve_goal_from_geo_target(
        current_x=0.5,
        current_y=1.25,
        current_lat_deg=current_lat_gcj,
        current_lon_deg=current_lon_gcj,
        target_lat_deg=target_lat_gcj,
        target_lon_deg=target_lon_gcj,
        coordinate_mode="gcj02",
    )

    assert math.isclose(goal_x, 0.5 + north_m, abs_tol=0.25)
    assert math.isclose(goal_y, 1.25 - east_m, abs_tol=0.25)


def test_heading_deg_to_map_yaw_rad_treats_90_deg_as_east():
    assert math.isclose(heading_deg_to_map_yaw_rad(0.0), 0.0, abs_tol=1.0e-6)
    assert math.isclose(
        heading_deg_to_map_yaw_rad(90.0), -math.pi / 2.0, abs_tol=1.0e-6
    )
    assert math.isclose(
        heading_deg_to_map_yaw_rad(270.0), math.pi / 2.0, abs_tol=1.0e-6
    )
