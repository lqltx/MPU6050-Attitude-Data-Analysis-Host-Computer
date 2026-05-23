# -*- coding: utf-8 -*-
"""校准数据持久化。"""

import datetime
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict


@dataclass
class CalibrationData:
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    yaw_drift_rate: float = 0.0


def load_calibration(path: Path) -> CalibrationData:
    if not path.exists():
        return CalibrationData()
    with open(path, "r", encoding="utf-8") as f:
        data: Dict[str, Any] = json.load(f)
    return CalibrationData(
        roll=float(data.get("roll", 0.0)),
        pitch=float(data.get("pitch", 0.0)),
        yaw=float(data.get("yaw", 0.0)),
        yaw_drift_rate=float(data.get("yaw_drift_rate", 0.0)),
    )


def save_calibration(path: Path, cal: CalibrationData) -> None:
    payload = {
        "roll": cal.roll,
        "pitch": cal.pitch,
        "yaw": cal.yaw,
        "yaw_drift_rate": cal.yaw_drift_rate,
        "timestamp": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
    }
    with open(path, "w", encoding="utf-8") as f:
        json.dump(payload, f, indent=4, ensure_ascii=False)
