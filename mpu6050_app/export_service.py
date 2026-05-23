# -*- coding: utf-8 -*-
"""姿态数据导出为文本文件。"""

import datetime
from pathlib import Path
from typing import Iterable, Tuple, Union


def save_attitude_export(
    filename: Union[str, Path],
    rows: Iterable[Tuple[str, float, float, float]],
    export_start_time: datetime.datetime,
) -> None:
    """rows: (timestamp_str, roll, pitch, yaw)"""
    path = Path(filename)
    rows = list(rows)
    with open(path, "w", encoding="utf-8") as f:
        f.write("# MPU6050姿态传感器数据导出文件\n")
        f.write(f"# 导出时间: {export_start_time.strftime('%Y-%m-%d %H:%M:%S')}\n")
        f.write("# 数据格式: [时间戳] Roll, Pitch, Yaw\n")
        f.write(f"# 数据点数: {len(rows)}\n")
        f.write("# " + "=" * 50 + "\n\n")
        for timestamp, roll, pitch, yaw in rows:
            f.write(f"[{timestamp}] {roll:.2f},{pitch:.2f},{yaw:.2f}\n")
