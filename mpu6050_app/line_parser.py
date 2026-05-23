# -*- coding: utf-8 -*-
"""串口行解析为姿态分量（与 UI 无关）。"""

import re
from dataclasses import dataclass
from typing import Optional


@dataclass
class ParsedAttitude:
    """解析结果：可为完整三轴或正则命中的部分轴。"""

    roll: Optional[float] = None
    pitch: Optional[float] = None
    yaw: Optional[float] = None


def _parse_regex_key_value(line: str) -> Optional[ParsedAttitude]:
    """Roll/Pitch/Yaw 键值对格式。"""
    patterns = {
        "roll": r"roll[:：=\s]+([+-]?\d+(?:\.\d+)?)",
        "pitch": r"pitch[:：=\s]+([+-]?\d+(?:\.\d+)?)",
        "yaw": r"yaw[:：=\s]+([+-]?\d+(?:\.\d+)?)",
    }
    roll = pitch = yaw = None
    found = False
    for attr, pattern in patterns.items():
        match = re.search(pattern, line, re.IGNORECASE)
        if match:
            val = float(match.group(1))
            if attr == "roll":
                roll = val
            elif attr == "pitch":
                pitch = val
            elif attr == "yaw":
                yaw = val
            found = True
    if found:
        return ParsedAttitude(roll=roll, pitch=pitch, yaw=yaw)
    return None


def parse_attitude_line(line: str) -> Optional[ParsedAttitude]:
    line = line.strip()
    if not line:
        return None

    # 1) 纯数字分隔（无字母）；失败则继续尝试正则
    if not any(c.isalpha() for c in line.replace(":", "").replace("=", "")):
        delimiters = [",", ";", " ", "\t"]
        data_parts = []
        for d in delimiters:
            if d in line:
                parts = [p.strip() for p in line.split(d) if p.strip()]
                if len(parts) >= 3:
                    data_parts = parts
                    break
        if len(data_parts) >= 3:
            try:
                r = float(data_parts[0])
                p = float(data_parts[1])
                y = float(data_parts[2])
                return ParsedAttitude(roll=r, pitch=p, yaw=y)
            except (ValueError, IndexError):
                pass

    return _parse_regex_key_value(line)


def is_full_triplet(parsed: ParsedAttitude) -> bool:
    return (
        parsed.roll is not None
        and parsed.pitch is not None
        and parsed.yaw is not None
    )
