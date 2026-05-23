# -*- coding: utf-8 -*-
"""模拟姿态数据生成（仅用于界面演示，非真实传感器数据）。"""

import math
import time


class DemoAttitudeGenerator:
    """按时间生成正弦组合姿态，输出与串口兼容的 `roll,pitch,yaw` 文本行。"""

    def __init__(self):
        self._t0 = 0.0

    def reset(self) -> None:
        self._t0 = time.perf_counter()

    def next_csv_line(self) -> str:
        t = time.perf_counter() - self._t0
        roll = 32.0 * math.sin(t * 0.75)
        pitch = 22.0 * math.sin(t * 0.55 + 0.9)
        yaw = 48.0 * math.sin(t * 0.32 + 0.4)
        return f"{roll:.4f},{pitch:.4f},{yaw:.4f}"
