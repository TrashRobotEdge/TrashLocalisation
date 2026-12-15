"""Lidar helpers shared by obstacle_detector and safety_filter. Pure Python, tested without ROS."""

import math


def closest_in_cone(ranges, angle_min, angle_increment, range_min, range_max, half_angle):
    """Closest valid range within ±half_angle (rad) of straight ahead, inf if none. TB3 scan: 0→2π, 0 = ahead."""
    closest = math.inf
    for i, r in enumerate(ranges):
        a = angle_min + i * angle_increment
        if abs(math.atan2(math.sin(a), math.cos(a))) <= half_angle and math.isfinite(r) and range_min < r < range_max:
            closest = min(closest, r)
    return closest


def closest_ahead(scan, half_angle):
    return closest_in_cone(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max, half_angle)
