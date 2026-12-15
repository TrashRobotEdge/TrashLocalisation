"""Frame maths shared by the nodes. Pure Python, tested without ROS."""

import math


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def normalize(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def rotate(q, v):
    """Rotate vector v by unit quaternion q (x, y, z, w)."""
    x, y, z = v
    tx = 2 * (q.y * z - q.z * y)
    ty = 2 * (q.z * x - q.x * z)
    tz = 2 * (q.x * y - q.y * x)
    return (x + q.w * tx + q.y * tz - q.z * ty, y + q.w * ty + q.z * tx - q.x * tz, z + q.w * tz + q.x * ty - q.y * tx)


def optical_to_odom(point, robot_xy, robot_yaw, camera_x_offset, can_radius=0.0):
    """Optical (x right, y down, z forward) → odom (x, y), camera on the centre line looking forward.

    The localiser's depth is the can's front surface: can_radius moves the point back to the can's centre."""
    forward = point[2] + camera_x_offset + can_radius
    left = -point[0]
    c, s = math.cos(robot_yaw), math.sin(robot_yaw)
    return robot_xy[0] + c * forward - s * left, robot_xy[1] + s * forward + c * left


def update_target(locked, measured, robot_xy, max_range, same_bearing, small_correction):
    """Which can to drive to, given the locked one and the newest measurement (both (x, y) in odom, or None).

    - Nothing locked: lock the measurement only within max_range. Far away the box is small and the localiser's
      median depth includes what is behind the can (a wall): the estimate lands past it (problems.md 15/12).
    - Locked: take the measurement when it is in the same direction from the robot (±same_bearing rad) and not
      farther, i.e. a closer and better look at the same can, or when it is a small correction (< small_correction m).
      Otherwise keep the lock: another can, or noise.
    """
    if measured is None:
        return locked
    d_measured = math.hypot(measured[0] - robot_xy[0], measured[1] - robot_xy[1])
    if locked is None:
        return measured if d_measured <= max_range else None
    if math.hypot(measured[0] - locked[0], measured[1] - locked[1]) <= small_correction:
        return measured
    d_locked = math.hypot(locked[0] - robot_xy[0], locked[1] - robot_xy[1])
    bearing_locked = math.atan2(locked[1] - robot_xy[1], locked[0] - robot_xy[0])
    bearing_measured = math.atan2(measured[1] - robot_xy[1], measured[0] - robot_xy[0])
    if abs(normalize(bearing_measured - bearing_locked)) <= same_bearing and d_measured <= d_locked + small_correction:
        return measured
    return locked
