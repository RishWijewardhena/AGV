"""Differential-drive conversions between the robot and its direct-drive hub motors (no ROS)."""

import math


def wheel_rpm(linear, angular, radius, separation, maximum):
    """Wheel speeds (r/min, + = forward) for a body velocity (m/s, rad/s, + = left turn).

    Both wheels are scaled by the same factor when one would exceed ``maximum``, so the robot
    keeps the commanded curve and only drives it slower.
    """
    per_metre = 60 / (2 * math.pi * radius)
    left = (linear - angular * separation / 2) * per_metre
    right = (linear + angular * separation / 2) * per_metre
    scale = max(1.0, abs(left) / maximum, abs(right) / maximum)
    return left / scale, right / scale


def rpm_to_rad_s(rpm):
    return rpm * 2 * math.pi / 60


def counts_to_rad(counts, counts_per_rev):
    return counts * 2 * math.pi / counts_per_rev
