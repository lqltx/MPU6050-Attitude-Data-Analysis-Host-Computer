# -*- coding: utf-8 -*-
"""应用级常量与路径。"""

from pathlib import Path

import matplotlib.pyplot as plt

APP_TITLE = "MPU6050姿态测量系统"
WINDOW_GEOMETRY = "1400x900"
CALIBRATION_FILENAME = "calibration.json"
ICON_FILENAME = "logo_MPU6050.png"


def project_root() -> Path:
    """项目根目录（含 main.py、calibration.json 的目录）。"""
    return Path(__file__).resolve().parent.parent


def icon_path() -> Path:
    return project_root() / ICON_FILENAME


def calibration_path() -> Path:
    return project_root() / CALIBRATION_FILENAME


def setup_matplotlib_chinese():
    plt.rcParams["font.sans-serif"] = ["SimHei"]
    plt.rcParams["axes.unicode_minus"] = False


# 模拟数据刷新间隔（毫秒），仅供展示
SIMULATION_TICK_MS = 50

# 串口行缓冲：工作线程仅入队，主线程轮询处理（线程安全）
SERIAL_QUEUE_MAX = 500
SERIAL_POLL_MS = 10
SERIAL_LINES_PER_FRAME = 200  # 单次 UI 周期内最多处理行数，避免长时间阻塞
