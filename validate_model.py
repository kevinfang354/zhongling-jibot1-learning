"""Compare measured gripper-tip positions with the two kinematic models (real2sim).

The project carries two geometries that disagree: the CAD MuJoCo model and the
firmware's 110/105/75/190 mm inverse kinematics. This tool reads the real servo
positions, computes where each model puts the gripper tip, and asks for the measured
tip position so the two can be compared and a constant tool offset fitted.

Measured coordinates are millimetres in the arm's base frame: origin at the base
rotation axis on the table, +Y pointing away from the arm, +Z up, as in the MuJoCo scene.
"""

import argparse
import json
import math
from pathlib import Path
import sys

import mujoco
import numpy as np

import jibot_lab  # noqa: F401  (puts LAB on sys.path)
from arm_link import FakeArm, SerialLink
from axis_map import CALIBRATION_FILE, load_axis_map
from console import enable_utf8_console
from joint_mirror import AXES, AXIS_NAMES
from live_scene import CadScene
from sim2real import Sim2Real, TOOL_DIR

DEFAULT_SAMPLES = TOOL_DIR / "model_validation.json"
BASE_HEIGHT, UPPER_ARM, FOREARM, TOOL = 110.0, 105.0, 75.0, 190.0


def firmware_angles(pulses):
    """The firmware's own joint angles in degrees for axes 000-003."""
    scale = 270 / 2000
    return ((1500 - pulses[0]) * scale,
            (pulses[1] - 1500) * scale + 90,
            (pulses[2] - 1500) * scale,
            (pulses[3] - 1500) * scale)


def firmware_tip(pulses):
    """Forward kinematics of the firmware model, in mm."""
    base, shoulder, elbow, wrist = (math.radians(value) for value in firmware_angles(pulses))
    alpha = wrist + shoulder - elbow
    radius = (UPPER_ARM * math.cos(shoulder) + FOREARM * math.cos(shoulder - elbow)
              + TOOL * math.cos(alpha))
    height = (BASE_HEIGHT + UPPER_ARM * math.sin(shoulder) + FOREARM * math.sin(shoulder - elbow)
              + TOOL * math.sin(alpha))
    return [radius * math.sin(base), radius * math.cos(base), height]


def cad_angles(pulses, axis_map):
    """CAD joint angles from pulses, with a note on where each angle came from."""
    base, shoulder, elbow, wrist = firmware_angles(pulses)
    nominal = {0: base, 1: -(shoulder - 90), 2: elbow, 3: -wrist}
    angles, sources = [], []
    for axis in AXES:
        pulse = pulses.get(axis)
        if pulse is not None and axis_map.usable(axis):
            try:
                angles.append(axis_map.degrees_at(axis, pulse))
                sources.append("标定")
                continue
            except ValueError:
                pass
        if pulse is not None and axis in nominal:
            angles.append(nominal[axis])
            sources.append("固件标称")
        else:
            angles.append(0.0)
            sources.append("未知")
    return angles, sources


def fk_tip(scene, angles):
    """Gripper tip of the CAD model for six angles, without joint-range checks."""
    data = mujoco.MjData(scene.model)
    data.qpos[scene.addresses] = np.deg2rad(angles)
    mujoco.mj_kinematics(scene.model, data)
    return ((data.site("tip_l").xpos + data.site("tip_r").xpos) * 500).tolist()


def compare(samples, scene, axis_map):
    """Per-model error against the measurements, before and after a constant offset."""
    report = {}
    for name in ("firmware", "cad"):
        errors = []
        for sample in samples:
            pulses = {int(axis): pulse for axis, pulse in sample["pulses"].items()}
            if name == "firmware":
                model = firmware_tip(pulses)
            else:
                model = fk_tip(scene, cad_angles(pulses, axis_map)[0])
            errors.append(np.subtract(sample["measured_mm"], model))
        errors = np.asarray(errors)
        offset = errors.mean(axis=0)
        residual = errors - offset
        report[name] = {
            "offset_mm": [round(float(value), 2) for value in offset],
            "rms_before_mm": round(float(np.sqrt((errors ** 2).sum(axis=1).mean())), 2),
            "rms_after_mm": round(float(np.sqrt((residual ** 2).sum(axis=1).mean())), 2),
            "max_before_mm": round(float(np.sqrt((errors ** 2).sum(axis=1).max())), 2),
            "max_after_mm": round(float(np.sqrt((residual ** 2).sum(axis=1).max())), 2),
        }
    return report


def print_report(report, count):
    print(f"\n{count} 组实测：")
    for name, label in (("firmware", "固件 110/105/75/190"), ("cad", "CAD MuJoCo 模型")):
        values = report[name]
        print(f"  {label}：原始 RMS {values['rms_before_mm']} mm（最大 {values['max_before_mm']}），"
              f"扣除常值偏移 {values['offset_mm']} mm 后 RMS {values['rms_after_mm']} mm"
              f"（最大 {values['max_after_mm']}）")
    print("  扣除常值偏移后仍有的残差，是模型几何或标定比例的问题，不能靠偏移消除。")


def parse_xyz(text):
    values = [float(value) for value in text.replace(",", " ").split()]
    if len(values) != 3 or not all(math.isfinite(value) for value in values):
        raise ValueError("需要三个数：X Y Z（mm）。")
    return values


def build_parser():
    parser = argparse.ArgumentParser(description="实测夹尖位置与两套运动学模型的对比（real2sim）。")
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--port", help="真机串口，例如 COM13")
    source.add_argument("--fake", action="store_true", help="用协议仿真臂演示流程")
    source.add_argument("--report", type=Path, help="对已保存的实测文件重新统计")
    parser.add_argument("--yes", action="store_true", help="确认连接真机（只读取位置，不下发动作）")
    parser.add_argument("--calibration", type=Path, default=None)
    parser.add_argument("--samples", type=Path, default=DEFAULT_SAMPLES)
    return parser


def main(argv=None):
    enable_utf8_console()
    args = build_parser().parse_args(argv)
    scene = CadScene()
    axis_map = load_axis_map(args.calibration or CALIBRATION_FILE, scene.ranges)

    if args.report:
        samples = json.loads(args.report.read_text(encoding="utf-8"))["samples"]
        print_report(compare(samples, scene, axis_map), len(samples))
        return 0

    if args.port:
        if not args.yes:
            print("连接真机需要同时给出 --yes。本工具只读取位置，不下发动作。")
            return 2
        runner = Sim2Real(SerialLink(), scene, axis_map, [0.0], [[0.0] * 6])
        runner.connect(args.port)
    else:
        runner = Sim2Real(FakeArm({axis: 1500 for axis in AXES}), scene, axis_map, [0.0], [[0.0] * 6])
        runner.connect("emulator")

    samples = []
    try:
        while len(samples) < 40:
            pulses = runner.read(AXES)
            if any(pulses.get(axis) is None for axis in (1, 2, 3)):
                print("001–003 有轴未回读，无法计算模型位置。")
                break
            cad, sources = cad_angles(pulses, axis_map)
            print(f"\n读数 {len(samples) + 1}  " + " ".join(
                f"{axis:03d}=P{pulses.get(axis)}" for axis in AXES))
            if pulses.get(0) is None:
                print("  固件模型夹尖  无法计算（000 未回读）")
            else:
                print("  固件模型夹尖  " + " ".join(f"{value:8.1f}" for value in firmware_tip(pulses)) + " mm")
            print("  CAD 模型夹尖  " + " ".join(f"{value:8.1f}" for value in fk_tip(scene, cad)) + " mm"
                  + "  （" + " ".join(f"{axis:03d}:{source}" for axis, source in zip(AXES, sources)) + "）")
            try:
                answer = input("实测夹尖 X Y Z（mm，底座坐标系；直接回车结束）：").strip()
            except EOFError:
                break
            if not answer:
                break
            try:
                samples.append({"pulses": {f"{axis:03d}": pulses[axis] for axis in AXES},
                                "measured_mm": parse_xyz(answer)})
            except ValueError as error:
                print(error)
    finally:
        runner.link.close()

    if not samples:
        print("没有录入实测数据。")
        return 0
    args.samples.write_text(json.dumps({"samples": samples}, ensure_ascii=False, indent=1) + "\n",
                            encoding="utf-8")
    print_report(compare(samples, scene, axis_map), len(samples))
    print(f"实测已保存：{args.samples}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
