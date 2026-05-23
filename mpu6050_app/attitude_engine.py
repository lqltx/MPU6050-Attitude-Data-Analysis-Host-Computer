# -*- coding: utf-8 -*-
"""姿态估计：滤波、Yaw 漂移补偿、与串口解析结果融合。"""

import time
from dataclasses import dataclass
from typing import Tuple

from mpu6050_app.filters import (
    low_pass_filter,
    low_pass_filter_angle,
    normalize_angle_deg,
)
from mpu6050_app.line_parser import ParsedAttitude, parse_attitude_line, is_full_triplet


@dataclass
class YawCalibSnapshot:
    start_time: float = 0.0
    start_yaw_raw: float = 0.0


class AttitudeEngine:
    """无 UI 依赖的姿态状态机。"""

    def __init__(self, filter_alpha: float = 0.5):
        self.filter_alpha = filter_alpha
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.target_roll = 0.0
        self.target_pitch = 0.0
        self.target_yaw = 0.0

        self.yaw_drift_rate = 0.0
        self.accumulated_yaw_drift = 0.0
        self.last_process_time = time.perf_counter()

        self.is_calibrating_yaw = False
        self.yaw_calib = YawCalibSnapshot()

        self.last_raw_line = ""

    def reset_connection_timebase(self) -> None:
        self.last_process_time = time.perf_counter()
        self.accumulated_yaw_drift = 0.0

    def process_line(
        self,
        raw_line: str,
        offsets: Tuple[float, float, float],
    ) -> bool:
        ro, po, yo = offsets
        current_time = time.perf_counter()
        dt = current_time - self.last_process_time
        self.last_process_time = current_time
        if dt > 1.0:
            dt = 0.0
        self.accumulated_yaw_drift += self.yaw_drift_rate * dt

        line = raw_line.strip()
        if not line:
            return False

        self.last_raw_line = line
        parsed = parse_attitude_line(line)
        if parsed is None:
            return False

        a = self.filter_alpha
        updated = False

        if is_full_triplet(parsed):
            r0, p0, y0 = parsed.roll, parsed.pitch, parsed.yaw
            if r0 is None or p0 is None or y0 is None:
                return False
            self.roll = low_pass_filter(a, r0 + ro, self.roll)
            self.pitch = low_pass_filter(a, p0 + po, self.pitch)
            raw_yaw = y0 + yo
            compensated = raw_yaw - self.accumulated_yaw_drift
            self.yaw = low_pass_filter_angle(a, compensated, self.yaw)
            self.yaw = normalize_angle_deg(self.yaw)
            updated = True
        else:
            if parsed.roll is not None:
                self.roll = low_pass_filter(a, parsed.roll + ro, self.roll)
                updated = True
            if parsed.pitch is not None:
                self.pitch = low_pass_filter(a, parsed.pitch + po, self.pitch)
                updated = True
            if parsed.yaw is not None:
                raw_yaw = parsed.yaw + yo
                compensated = raw_yaw - self.accumulated_yaw_drift
                self.yaw = low_pass_filter_angle(a, compensated, self.yaw)
                self.yaw = normalize_angle_deg(self.yaw)
                updated = True

        if updated:
            self.target_roll = self.roll
            self.target_pitch = self.pitch
            self.target_yaw = self.yaw
        return updated

    def begin_yaw_drift_calibration(self) -> None:
        self.is_calibrating_yaw = True
        self.yaw_calib.start_time = time.perf_counter()
        self.yaw_calib.start_yaw_raw = self.yaw + self.accumulated_yaw_drift

    def finish_yaw_drift_calibration(self) -> Tuple[bool, float, float]:
        """返回 (是否有效时长, 本次测得的残余漂移率, 校准时长秒)。"""
        self.is_calibrating_yaw = False
        duration = time.perf_counter() - self.yaw_calib.start_time
        if duration <= 5.0:
            return False, 0.0, duration
        end_yaw = self.yaw + self.accumulated_yaw_drift
        diff = end_yaw - self.yaw_calib.start_yaw_raw
        while diff > 180:
            diff -= 360
        while diff < -180:
            diff += 360
        remaining = diff / duration
        return True, remaining, duration

    def add_yaw_drift_rate(self, delta: float) -> None:
        self.yaw_drift_rate += delta
