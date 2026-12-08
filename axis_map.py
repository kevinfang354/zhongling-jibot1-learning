"""Per-axis conversion between MuJoCo joint angles and Jibot1 servo pulses.

The two-point AxisCalibration written by the live-tuning GUI is reused as-is, so the
GUI stays the only place where calibration is edited. Nothing here writes to the
original project.
"""

from dataclasses import dataclass
import json
from pathlib import Path
import re

import jibot_lab  # noqa: F401  (puts LAB on sys.path)
from joint_mirror import AXES, AXIS_NAMES, AxisCalibration
from live_trials import AXIS_ORDER

CALIBRATION_FILE = jibot_lab.LAB / "live_axis_calibration.json"
GRASP_CONFIG_FILE = jibot_lab.LAB / "grasp_config.json"
DEFAULT_POSE = re.compile(r"#([0-9]{3})P([0-9]{4})T")

# The firmware's own inverse kinematics assumes these for axes 000-003. They are a
# starting guess for calibration, not a measurement: axis 004 measures 8.54 P/deg.
NOMINAL_PULSES_PER_DEG = 2000 / 270
NOMINAL_ZERO_PULSE = 1500
NOMINAL_SIGN = {0: -1, 1: -1, 2: +1, 3: -1}


def nominal_pulse(axis, degrees):
    """Firmware-nominal pulse for a CAD joint angle. Unverified for this arm."""
    return NOMINAL_ZERO_PULSE + NOMINAL_SIGN[axis] * NOMINAL_PULSES_PER_DEG * degrees


def nominal_degrees(axis, pulse):
    return (pulse - NOMINAL_ZERO_PULSE) / (NOMINAL_SIGN[axis] * NOMINAL_PULSES_PER_DEG)


def default_pose_pulses(path=GRASP_CONFIG_FILE):
    """The real initial pose stored in grasp_config.json, as {axis: pulse}."""
    payload = json.loads(Path(path).read_text(encoding="utf-8"))
    command = payload["pick"]["default_pose"]
    pulses = {int(axis): int(pulse) for axis, pulse in DEFAULT_POSE.findall(command)}
    if sorted(pulses) != list(AXES):
        raise ValueError("grasp_config.json 的默认姿态不是 000–005 六条指令。")
    return pulses


@dataclass(frozen=True)
class AxisMap:
    calibrations: dict
    axis000_verified: bool
    source: Path

    @property
    def axes(self):
        return tuple(sorted(self.calibrations))

    def has(self, axis):
        return axis in self.calibrations

    def usable(self, axis):
        """Calibrated, and for the base also verified against its special reply packet."""
        return axis in self.calibrations and (axis != 0 or self.axis000_verified)

    def pulse(self, axis, degrees):
        return self.calibrations[axis].pulse(degrees)

    def degrees_at(self, axis, pulse):
        return self.calibrations[axis].degrees_at(pulse)

    def describe(self, ranges):
        lines = [f"标定文件：{self.source}"]
        for axis in AXES:
            name = f"{axis:03d} {AXIS_NAMES[axis]}"
            if not self.has(axis):
                lines.append(f"  {name}：未标定")
                continue
            calibration = self.calibrations[axis]
            lo, hi = calibration.degrees
            plo, phi = calibration.pulses
            note = ""
            if axis == 0 and not self.axis000_verified:
                note = "（特殊回包未验证，不可用于运动）"
            lines.append(f"  {name}：{lo:+.2f}°…{hi:+.2f}° ↔ P{plo}…P{phi}，"
                         f"{calibration.slope:+.2f} P/°{note}")
            joint_lo, joint_hi = ranges[axis]
            if lo > joint_lo + 1e-6 or hi < joint_hi - 1e-6:
                lines.append(f"      模型范围 {joint_lo:+.0f}°…{joint_hi:+.0f}°，"
                             f"标定只覆盖其中 {lo:+.1f}°…{hi:+.1f}°")
        return lines


def load_axis_map(path=CALIBRATION_FILE, ranges=None):
    path = Path(path)
    if not path.is_file():
        return AxisMap({}, False, path)
    payload = json.loads(path.read_text(encoding="utf-8"))
    if payload.get("axis_order") != AXIS_ORDER:
        raise ValueError("标定文件的轴顺序不匹配。")
    verified = payload.get("axis000_feedback_verified", False)
    if type(verified) is not bool:
        raise ValueError("000 特殊回包验证标记有误。")
    calibrations = {}
    for key, values in payload["axes"].items():
        axis = AXIS_ORDER.index(key)
        calibration = AxisCalibration(**values)
        if ranges is not None:
            calibration.validate(ranges[axis])
        calibrations[axis] = calibration
    return AxisMap(calibrations, verified and 0 in calibrations, path)


def synthetic_axis_map(ranges, zero_pulses, slope=8.0, limit=120.0):
    """A calibration for the hardware emulator only. Never use it on the real arm."""
    calibrations = {}
    for axis in AXES:
        lo, hi = (float(value) for value in ranges[axis])
        zero = zero_pulses[axis]
        signed = NOMINAL_SIGN.get(axis, 1) * abs(slope)
        # Pulses must stay inside 520-2480; the joint range may be wider than that allows.
        low_edge, high_edge = (520, 2480) if signed > 0 else (2480, 520)
        deg_lo = max(lo, (low_edge - zero) / signed)
        deg_hi = min(hi, (high_edge - zero) / signed)
        a, b = max(deg_lo, -limit), min(deg_hi, limit)
        calibration = AxisCalibration(deg_a=a, pulse_a=round(zero + signed * a),
                                      deg_b=b, pulse_b=round(zero + signed * b))
        calibration.validate(ranges[axis])
        calibrations[axis] = calibration
    return AxisMap(calibrations, True, Path("<emulator>"))
