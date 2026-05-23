# -*- coding: utf-8 -*-
"""姿态滤波与平滑（纯函数，便于单测）。"""


def low_pass_filter(alpha: float, current: float, previous: float) -> float:
    return alpha * current + (1.0 - alpha) * previous


def low_pass_filter_angle(alpha: float, current: float, previous: float) -> float:
    diff = current - previous
    while diff > 180:
        diff -= 360
    while diff < -180:
        diff += 360
    return previous + alpha * diff


def smooth_transition(
    current: float,
    target: float,
    step_min: float = 0.3,
    step_max: float = 5.0,
) -> float:
    diff = target - current
    step = min(step_max, max(step_min, abs(diff) * 0.5))
    if abs(diff) < step:
        return target
    return current + step * (1 if diff > 0 else -1)


def normalize_angle_deg(angle: float) -> float:
    a = angle
    while a > 180:
        a -= 360
    while a < -180:
        a += 360
    return a
