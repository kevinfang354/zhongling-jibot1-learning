"""PC 端保护参数。来源、单位与限制见 docs/参数手册.md。"""
import json
from pathlib import Path

import numpy as np

FLOOR_MM = 18.0
# 2026-12-19 应用户要求取消平台操作的高度下限拦截；FLOOR_MM 仅保留给 E4 测高与论文校验。
FLOOR_GUARD = False
DROP_MM = 4.0
SPAN_MM = 2.0
RATE = np.array([200., 320., 320., 280., 300., 220.])
ACCEL = np.array([500., 720., 720., 620., 700., 500.])
RATE.flags.writeable = ACCEL.flags.writeable = False

HOLD = np.array([3, 3, 3, 3, 3, 2])
MAX_FILTER = np.array([4., 4., 4., 4., 4., 0.])


SETTINGS_FILE = Path(__file__).resolve().parents[1] / "twin_settings.json"
DEFAULT_POSE = (1500, 2200, 2200, 850, 1500, 1500)


def default_settings() -> dict:
    return {
        "port": "",
        "closed_loop": True,          # 到位后用回读值补偿误差
        "closed_loop_deadband": 4,    # P，残差不超过它就不再补偿
        "closed_loop_max_attempts": 2,
        "closed_loop_skip": [3],      # 003 腕俯仰有回差，闭环补发会越补越偏
        "home_pose": list(DEFAULT_POSE),   # 可保存的蜷缩/默认姿态
        "axes": {
            "000": {"name": "底座", "sign": -1, "zero": 1500, "ppd": 7.41},
            "001": {"name": "肩关节", "sign": 1, "zero": 1500, "ppd": 7.41},
            "002": {"name": "肘关节", "sign": 1, "zero": 1500, "ppd": 7.41},
            "003": {"name": "腕俯仰", "sign": 1, "zero": 1500, "ppd": 7.41},
            "004": {"name": "腕旋转", "sign": 1, "zero": 1500, "ppd": 8.54},
            "005": {"name": "夹爪", "sign": 1, "zero": 1500, "ppd": 7.41},
        },
        "jaw": {"open": 1240, "closed": 1444, "max_deg": 35.0,
                "grip": 1384, "squeeze": 8},
    }


def load_settings(path=SETTINGS_FILE) -> dict:
    try:
        saved = json.loads(path.read_text(encoding="utf-8")) if path.is_file() else {}
    except (OSError, ValueError):
        saved = {}
    return migrate(saved)


def migrate(saved) -> dict:
    """沿用旧文件按白名单合并及缺省补齐规则。"""
    settings = default_settings()
    if isinstance(saved, dict):
        for axis, values in saved.get("axes", {}).items():
            if axis in settings["axes"] and isinstance(values, dict):
                settings["axes"][axis].update(
                    {k: values[k] for k in ("sign", "zero", "ppd") if k in values})
        for key in ("open", "closed", "grip", "squeeze", "max_deg"):
            if key in saved.get("jaw", {}):
                settings["jaw"][key] = saved["jaw"][key]
        if isinstance(saved.get("port"), str):
            settings["port"] = saved["port"]
        if isinstance(saved.get("closed_loop"), bool):
            settings["closed_loop"] = saved["closed_loop"]
        for key, low, high in (("closed_loop_deadband", 0, 60),
                               ("closed_loop_max_attempts", 0, 5)):
            if isinstance(saved.get(key), (int, float)):
                settings[key] = int(max(low, min(high, saved[key])))
        skip = saved.get("closed_loop_skip")
        if isinstance(skip, list):
            settings["closed_loop_skip"] = sorted({
                int(axis) for axis in skip
                if isinstance(axis, (int, float)) and 0 <= axis <= 5})
        home = saved.get("home_pose")
        if isinstance(home, list) and len(home) == 6:
            settings["home_pose"] = [
                int(max(500, min(2500, value))) for value in home]
    return settings


def save_settings(settings: dict, path=SETTINGS_FILE) -> None:
    path.write_text(json.dumps(settings, ensure_ascii=False, indent=2), encoding="utf-8")


def apply_settings(current, settings):
    for axis, values in settings.get("axes", {}).items():
        if axis in current["axes"]:
            for key in ("sign", "zero", "ppd"):
                if key in values:
                    value = values[key]
                    if key == "sign":
                        value = 1 if value >= 0 else -1
                    elif key == "zero":
                        value = int(max(500, min(2500, value)))
                    else:
                        value = float(max(0.5, min(50.0, value)))
                    current["axes"][axis][key] = value
    jaw = settings.get("jaw", {})
    for key in ("open", "closed"):
        if key in jaw:
            current["jaw"][key] = int(max(500, min(2500, jaw[key])))
    if "max_deg" in jaw:
        current["jaw"]["max_deg"] = float(max(5, min(80, jaw["max_deg"])))
    if "closed_loop" in settings:
        current["closed_loop"] = bool(settings["closed_loop"])
    if "closed_loop_deadband" in settings:
        current["closed_loop_deadband"] = int(
            max(0, min(60, settings["closed_loop_deadband"])))
    if "closed_loop_max_attempts" in settings:
        current["closed_loop_max_attempts"] = int(
            max(0, min(5, settings["closed_loop_max_attempts"])))
