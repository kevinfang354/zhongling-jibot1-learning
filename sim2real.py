"""Execute a MuJoCo joint trajectory on Jibot1 with position feedback.

Every waypoint runs the same loop:
  measured pulses -> sim angles (real2sim) -> collision pre-check in MuJoCo
  -> servo command -> echo check -> settle -> read back twice -> tolerance check
Any fault sends $DST! and stops. Only calibrated axes are ever commanded.
"""

import argparse
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
import json
from pathlib import Path
import sys
import time

import numpy as np

import jibot_lab  # noqa: F401  (puts LAB on sys.path)
from arm_link import MOTION_FRAME, FakeArm, SerialLink
from axis_map import (CALIBRATION_FILE, load_axis_map, nominal_pulse, synthetic_axis_map)
from console import enable_utf8_console
from joint_mirror import AXES, AXIS_NAMES
from live_scene import CadScene, SceneSettings
from position_reader import PositionReader
from trajectory import (ContactPolicy, load, plan_grasp, resample, segment_report, simulate,
                        tip_at, write_trajectory)

TOOL_DIR = Path(__file__).resolve().parent
DEFAULT_LOG_DIR = TOOL_DIR / "logs"
REJECTIONS = (b"@KMS_INVALID!", b"@KMS_UNREACHABLE!", b"@GroupMissing!")


class Abort(RuntimeError):
    """Stop the run and the arm."""


@dataclass(frozen=True)
class Options:
    speed_pulses_per_s: float = 120.0
    tolerance_pulses: int = 15
    still_pulses: int = 5
    held_drift_pulses: int = 12
    max_step_deg: float = 6.0
    min_move_ms: int = 300
    settle_s: float = 0.25
    still_s: float = 0.15
    deadband_pulses: int = 4
    hold_uncalibrated: bool = False
    policy: ContactPolicy = ContactPolicy()

    def validate(self):
        if not 10 <= self.speed_pulses_per_s <= 2000:
            raise ValueError("速度须在 10–2000 P/s 之间。")
        if not 1 <= self.tolerance_pulses <= 60:
            raise ValueError("到位容差须在 1–60 P 之间。")
        if not 0.5 <= self.max_step_deg <= 30:
            raise ValueError("单步角度上限须在 0.5–30° 之间。")
        if not 100 <= self.min_move_ms <= 3000:
            raise ValueError("最短动作时间须在 100–3000 ms 之间。")


class RunLog:
    def __init__(self, directory, **header):
        directory = Path(directory)
        directory.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
        self.path = directory / f"sim2real_{stamp}.jsonl"
        self.stream = self.path.open("x", encoding="utf-8")
        self.write("header", **header)

    def write(self, event, **payload):
        self.stream.write(json.dumps({"event": event, **payload}, ensure_ascii=False,
                                     allow_nan=False) + "\n")
        self.stream.flush()

    def close(self):
        self.stream.close()


def plan_axes(axis_map, targets):
    """Axes the trajectory needs, the ones that may move, and the ones that block it."""
    targets = np.asarray(targets, dtype=float)
    span = np.abs(targets - targets[0]).max(axis=0)
    needed = tuple(axis for axis in AXES if span[axis] > 0.5)
    moving = tuple(axis for axis in needed if axis_map.usable(axis))
    blocked = tuple(axis for axis in needed if axis not in moving)
    return needed, moving, blocked


def describe_blocked(axis_map, blocked):
    parts = []
    for axis in blocked:
        reason = "000 的特殊回包未验证" if axis_map.has(axis) else "未标定"
        parts.append(f"{axis:03d} {AXIS_NAMES[axis]}（{reason}）")
    return "、".join(parts)


def move_duration(delta_pulses, options):
    ms = int(np.ceil(delta_pulses / options.speed_pulses_per_s * 1000))
    return min(9999, max(options.min_move_ms, ms))


def position_frame(moves, durations):
    frames = [f"#{axis:03d}P{pulse:04d}T{durations[axis]:04d}!".encode("ascii")
              for axis, pulse in sorted(moves.items())]
    return frames[0] if len(frames) == 1 else b"{" + b"".join(frames) + b"}"


class Sim2Real:
    def __init__(self, link, scene, axis_map, times, targets, options=Options(), log=None, say=print,
                 on_waypoint=None, on_start=None, should_abort=None):
        self.link = link
        self.scene = scene
        self.axis_map = axis_map
        self.times = np.asarray(times, dtype=float)
        self.targets = np.asarray(targets, dtype=float)
        self.options = options
        self.log = log
        self.say = say
        self.on_waypoint = on_waypoint
        self.on_start = on_start
        self.should_abort = should_abort
        self.active = False
        self.status = ""
        self.moving = ()
        self.held_checked = ()
        self._stopping = False

    @property
    def connected(self):
        return self.link.device is not None

    # --- serial -----------------------------------------------------------
    def _watch(self, event):
        if not self.active:
            return
        if event == b"Jibot1 HAL ready":
            raise Abort("主控重启（收到 Jibot1 HAL ready）")
        if event == b"@TRAJ_BUSY!":
            raise Abort("主控正在执行其他任务（@TRAJ_BUSY!）")
        if event in REJECTIONS:
            raise Abort(f"主控拒绝指令：{event.decode()}")

    def _cancelled(self):
        return self.should_abort is not None and not self._stopping and self.should_abort()

    def _loop(self, timeout, on_event=None, on_idle=None):
        """Feed serial events to the handlers until one returns True or time runs out."""
        deadline = time.monotonic() + timeout
        while True:
            now = time.monotonic()
            for event in self.link.events():
                self._watch(event)
                if on_event is not None and on_event(event, now):
                    return True
            if on_idle is not None and on_idle(time.monotonic()):
                return True
            if self._cancelled():
                raise Abort("已按用户请求停止。")
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.004)

    def connect(self, port):
        self.link.open(port)
        self.link.write(b"$GETA!")
        if not self._loop(1.5, on_event=lambda event, now: event == b"AAA"):
            self.link.close()
            raise Abort(f"{port} 未收到 AAA 握手。请确认端口并关闭占用串口的其他上位机。")

    def read(self, axes=AXES):
        axes = tuple(int(axis) for axis in axes)
        reader = PositionReader()
        reader.start(self.link.write, time.monotonic(), axes=axes)

        def on_event(event, now):
            reader.on_event(event, now)
            return False

        def on_idle(now):
            return reader.tick(self.link.write, now) is not None

        if not self._loop(len(axes) * 0.3 + 1.0, on_event, on_idle):
            reader.cancel()
            raise Abort("读取位置超时。")
        return reader.results.copy()

    def send(self, moves, durations):
        frames = {axis: f"#{axis:03d}P{pulse:04d}T{durations[axis]:04d}!".encode("ascii")
                  for axis, pulse in moves.items()}
        command = position_frame(moves, durations)
        self.link.write(command)
        seen = set()

        def on_event(event, now):
            match = MOTION_FRAME.fullmatch(event)
            if match is not None and frames.get(int(match[1])) == event:
                seen.add(int(match[1]))
            return len(seen) == len(frames)

        if not self._loop(1.2, on_event):
            raise Abort(f"动作指令未在 1.2 s 内收到完整回显：{command.decode('ascii')}")

    def stop(self):
        if not self.connected:
            return
        self._stopping = True
        try:
            self.link.write(b"$DST!")
            echoed = self._loop(1.2, on_event=lambda event, now: event == b"#255PDST!")
            self.status = "已发送停止指令并收到回显。" if echoed else "停止指令未获回显，请确认真机已停住。"
        except (Abort, OSError) as error:
            self.status = f"停止指令发送失败，请检查真机是否已停住：{error}"
        finally:
            self.link.close()

    # --- run --------------------------------------------------------------
    def run(self):
        try:
            summary = self._run()
        except BaseException as error:
            # Includes Ctrl+C: the arm is stopped before the error travels on.
            self.status = f"已中止：{error}"
            if self.log is not None:
                self.log.write("abort", reason=str(error))
            self.stop()
            raise
        return summary

    def _sim_angles(self, measured, fallback):
        """Measured pulses as sim angles. Uncalibrated axes keep the plan's own start pose."""
        angles = np.array(fallback, dtype=float)
        for axis in self.axis_map.axes:
            pulse = measured.get(axis)
            if pulse is None:
                continue
            try:
                angles[axis] = self.axis_map.degrees_at(axis, pulse)
            except ValueError as error:
                if axis in self.moving:
                    raise Abort(f"{axis:03d} {error} 请先把它点动回标定区间。") from error
        return angles

    def _verify(self, index, moves, before, first, second):
        options = self.options
        for axis, pulse in moves.items():
            a, b = first.get(axis), second.get(axis)
            if a is None or b is None:
                raise Abort(f"路点 {index}：{axis:03d} 未回读位置。")
            if abs(a - pulse) > options.tolerance_pulses or abs(b - pulse) > options.tolerance_pulses:
                raise Abort(f"路点 {index}：{axis:03d} 未到位，目标 P{pulse}，实测 P{a} → P{b}。")
            if abs(b - a) > options.still_pulses:
                raise Abort(f"路点 {index}：{axis:03d} 仍在移动，P{a} → P{b}。")
        for axis in self.held_checked:
            a, b = first.get(axis), second.get(axis)
            if a is None or b is None or before.get(axis) is None:
                continue
            if max(abs(a - before[axis]), abs(b - before[axis])) > options.held_drift_pulses:
                raise Abort(f"路点 {index}：未下发动作的 {axis:03d} 位置变化超过 "
                            f"{options.held_drift_pulses} P（P{before[axis]} → P{a} → P{b}）。")

    def _run(self):
        options = self.options
        needed, moving, blocked = plan_axes(self.axis_map, self.targets)
        if blocked and not options.hold_uncalibrated:
            raise Abort("轨迹需要这些轴，但它们不能运动：" + describe_blocked(self.axis_map, blocked)
                        + "。请先在联调工具里完成标定；确实要保持不动请加 --hold-uncalibrated。")
        self.moving = moving
        self.held_checked = tuple(axis for axis in self.axis_map.axes if axis not in moving)
        if blocked:
            self.say(f"警告：{'、'.join(f'{axis:03d}' for axis in blocked)} 保持不动，"
                     "仿真里的这些轴只是按轨迹起点假设，碰撞预检不可靠。")

        report = simulate(self.scene, self.times, self.targets, options.policy)
        if report.collided:
            raise Abort("仿真预检发现碰撞：" + "、".join(report.contacts))
        self.say(f"仿真预检通过：{len(self.times)} 个路点，{report.simulated_s:.1f} s，"
                 f"夹尖最低 Z {report.min_tip_z_mm:.1f} mm"
                 + (f"，预期接触 {'、'.join(report.allowed)}" if report.allowed else ""))
        if not moving:
            raise Abort("没有可运动的已标定轴。")

        measured = self.read(AXES)
        for axis in moving:
            if measured.get(axis) is None:
                raise Abort(f"{axis:03d} 未读到位置，不能作为跟随起点。")
        import hold_guard
        self.active = True
        self._sim_angles(measured, self.targets[0])
        poses = []
        for index, row in enumerate(self.targets):
            pose = dict(measured)
            for j in moving:
                try:
                    pose[j] = self.axis_map.pulse(j, float(row[j]))
                except ValueError as error:
                    raise Abort(f"路点 {index + 1} 的 {j:03d}：{error}") from error
            poses.append(pose)
        try:
            hold_guard.require([measured, *poses])
        except ValueError as error:
            raise Abort(str(error)) from error
        if self.on_start is not None:
            self.on_start(measured)
        self.say("实测起点 P " + " ".join(f"{axis:03d}={measured.get(axis)}" for axis in AXES))
        self.say("运动轴 " + "、".join(f"{axis:03d} {AXIS_NAMES[axis]}" for axis in moving))

        rows = []
        began = time.monotonic()
        for index in range(len(self.times)):
            if self._cancelled():
                raise Abort("已按用户请求停止。")
            angles = self.targets[index]
            target_pulses = {axis: poses[index][axis] for axis in moving}
            sim_now = self._sim_angles(measured, self.targets[0])
            if np.abs(angles - sim_now).max() > 1e-6:
                segment = segment_report(self.scene, sim_now, angles, options.policy)
                if segment.collided:
                    raise Abort(f"路点 {index + 1} 从实测姿态出发在仿真中发生碰撞："
                                + "、".join(segment.contacts))
            moves = {axis: pulse for axis, pulse in target_pulses.items()
                     if abs(pulse - measured[axis]) > options.deadband_pulses}
            if moves:
                durations = {axis: move_duration(abs(pulse - measured[axis]), options)
                             for axis, pulse in moves.items()}
                try:
                    hold_guard.require([measured, {**measured, **moves}])
                except ValueError as error:
                    raise Abort(str(error)) from error
                self.send(moves, durations)
                self._loop(max(durations.values()) / 1000 + options.settle_s)
                first = self.read(AXES)
                self._loop(options.still_s)
                second = self.read(AXES)
                self._verify(index + 1, moves, measured, first, second)
                measured = {axis: second.get(axis) for axis in AXES}
            planned_tip = tip_at(self.scene, angles)
            sim_tip = tip_at(self.scene, self._sim_angles(measured, self.targets[0]))
            row = {
                "index": index + 1,
                "t": round(float(self.times[index]), 4),
                "target_deg": [round(float(value), 3) for value in angles],
                "target_p": {str(axis): pulse for axis, pulse in target_pulses.items()},
                "moved_p": {str(axis): pulse for axis, pulse in moves.items()},
                "measured_p": {str(axis): measured.get(axis) for axis in AXES},
                "planned_tip_mm": [round(value, 2) for value in planned_tip],
                "sim_tip_mm": [round(value, 2) for value in sim_tip],
                "elapsed_s": round(time.monotonic() - began, 3),
            }
            rows.append(row)
            if self.log is not None:
                self.log.write("waypoint", **row)
            if self.on_waypoint is not None:
                self.on_waypoint(row)
            if moves:
                tip_error = float(np.linalg.norm(np.subtract(sim_tip, planned_tip)))
                self.say(f"路点 {index + 1:02d}/{len(self.times)}  " + " ".join(
                    f"{axis:03d}:P{moves[axis]}/{measured.get(axis)}" for axis in sorted(moves))
                    + f"  夹尖偏差 {tip_error:.1f} mm")

        worst = {axis: 0 for axis in moving}
        tip_errors = []
        for row in rows:
            for key, pulse in row["moved_p"].items():
                measured_pulse = row["measured_p"][key]
                if measured_pulse is not None:
                    worst[int(key)] = max(worst[int(key)], abs(measured_pulse - pulse))
            if row["moved_p"]:
                tip_errors.append(float(np.linalg.norm(np.subtract(row["sim_tip_mm"],
                                                                  row["planned_tip_mm"]))))
        return {
            "waypoints": len(rows),
            "moved": sum(1 for row in rows if row["moved_p"]),
            "seconds": round(time.monotonic() - began, 2),
            "worst_pulse_error": {f"{axis:03d}": value for axis, value in worst.items()},
            "tip_error_mm": {"max": round(max(tip_errors), 2), "mean": round(float(np.mean(tip_errors)), 2)},
            "final_pulses": {f"{axis:03d}": measured.get(axis) for axis in AXES},
        }


def dry_run(scene, axis_map, times, targets, options, say):
    """Show the commands a run would send, without any hardware."""
    needed, moving, blocked = plan_axes(axis_map, targets)
    say(f"轨迹需要轴 {'、'.join(f'{axis:03d}' for axis in needed)}；"
        f"可运动 {'、'.join(f'{axis:03d}' for axis in moving) or '无'}；"
        f"受阻 {'、'.join(f'{axis:03d}' for axis in blocked) or '无'}")
    if blocked:
        say("受阻原因：" + describe_blocked(axis_map, blocked))
    report = simulate(scene, times, targets, options.policy)
    say(f"仿真预检：{report.simulated_s:.1f} s，夹尖最低 Z {report.min_tip_z_mm:.1f} mm，"
        + ("碰撞 " + "、".join(report.contacts) if report.collided else "无碰撞")
        + (f"，预期接触 {'、'.join(report.allowed)}" if report.allowed else ""))
    if not moving:
        return
    pulses = {axis: axis_map.pulse(axis, float(targets[0][axis])) for axis in moving}
    for index, (t, angles) in enumerate(zip(times, targets), start=1):
        moves = {}
        durations = {}
        for axis in moving:
            pulse = axis_map.pulse(axis, float(angles[axis]))
            delta = abs(pulse - pulses[axis])
            if delta > options.deadband_pulses:
                moves[axis] = pulse
                durations[axis] = move_duration(delta, options)
            pulses[axis] = pulse
        line = "  ".join(f"{axis:03d} {angles[axis]:+7.2f}° P{moves[axis]:04d} T{durations[axis]:04d}"
                         for axis in sorted(moves))
        say(f"{index:02d} t={t:6.2f}  {line or '无动作'}")


def build_parser():
    parser = argparse.ArgumentParser(
        description="把 MuJoCo 关节轨迹下发到 Jibot1，并按实测位置回读核对。",
        epilog="真机运行前请先在联调工具里标定需要运动的轴，并确认行程内没有障碍。")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--status", action="store_true", help="只打印标定状态，不连接硬件")
    mode.add_argument("--trajectory", type=Path, help="关节轨迹 JSON，或联调工具记录的 JSONL")
    mode.add_argument("--grasp", nargs=3, type=float, metavar=("X", "Y", "SIDE"),
                      help="用仿真抓取示例规划位于 (X, Y)、边长 SIDE 的方块，单位 mm")
    hardware = parser.add_mutually_exclusive_group()
    hardware.add_argument("--dry-run", action="store_true", help="只做仿真预检并列出指令")
    hardware.add_argument("--fake", action="store_true", help="用协议仿真臂跑完整流程")
    hardware.add_argument("--port", help="真机串口，例如 COM13")
    parser.add_argument("--yes", action="store_true", help="确认向真机下发动作")
    parser.add_argument("--calibration", type=Path, default=None, help="标定文件，默认读取联调工具的那份")
    parser.add_argument("--speed", type=float, default=120.0, help="舵机速度上限，P/s（默认 120）")
    parser.add_argument("--tolerance", type=int, default=15, help="到位容差，P（默认 15）")
    parser.add_argument("--max-step-deg", type=float, default=6.0, help="单步最大角度（默认 6°）")
    parser.add_argument("--hold-uncalibrated", action="store_true", help="未标定的轴保持不动而不是中止")
    parser.add_argument("--allow-grasp-contact", action="store_true", help="允许夹爪接触障碍物")
    parser.add_argument("--table-z", type=float, default=0.0, help="仿真桌面高度，mm")
    parser.add_argument("--obstacle", nargs=4, type=float, metavar=("X", "Y", "SIDE", "HEIGHT"),
                        help="在仿真预检中加入障碍物，mm")
    parser.add_argument("--block-height", type=float, default=30.0, help="--grasp 的方块高度，mm")
    parser.add_argument("--fake-start", help="--fake 的起始 P 值，六个逗号分隔整数，默认全 1500")
    parser.add_argument("--export", type=Path, help="把规划出的轨迹另存为 JSON")
    parser.add_argument("--log-dir", type=Path, default=DEFAULT_LOG_DIR)
    return parser


def main(argv=None):
    enable_utf8_console()
    args = build_parser().parse_args(argv)
    settings = SceneSettings(table_z_mm=args.table_z)
    if args.obstacle:
        x, y, side, height = args.obstacle
        settings = SceneSettings(table_z_mm=args.table_z, obstacle=True, box_x_mm=x, box_y_mm=y,
                                 box_side_mm=side, box_height_mm=height)
    scene = CadScene(settings)

    if args.status:
        axis_map = load_axis_map(args.calibration or CALIBRATION_FILE, scene.ranges)
        for line in axis_map.describe(scene.ranges):
            print(line)
        print("固件标称（未经实测，仅供标定时参考）：")
        for axis in (0, 1, 2, 3):
            lo, hi = scene.ranges[axis]
            print(f"  {axis:03d} {AXIS_NAMES[axis]}：0° ↔ P1500，{2000 / 270:.2f} P/°，"
                  f"{lo:+.0f}° ↔ P{nominal_pulse(axis, lo):.0f}，{hi:+.0f}° ↔ P{nominal_pulse(axis, hi):.0f}")
        return 0

    policy = ContactPolicy(grasp=args.allow_grasp_contact)
    if args.grasp:
        settings, times, targets = plan_grasp(*args.grasp, height_mm=args.block_height,
                                              table_z_mm=args.table_z)
        scene = CadScene(settings)
        policy = ContactPolicy(grasp=True)
    else:
        times, targets = load(args.trajectory, scene.ranges)
    if args.export:
        write_trajectory(args.export, times, targets, note="planned by Jibot1_Sim2Real")
        print(f"轨迹已导出：{args.export}")
    try:
        options = Options(speed_pulses_per_s=args.speed, tolerance_pulses=args.tolerance,
                          max_step_deg=args.max_step_deg, hold_uncalibrated=args.hold_uncalibrated,
                          policy=policy)
        options.validate()
    except ValueError as error:
        print(error)
        return 2
    times, targets = resample(times, targets, options.max_step_deg)

    if args.dry_run:
        dry_run(scene, load_axis_map(args.calibration or CALIBRATION_FILE, scene.ranges),
                times, targets, options, print)
        return 0

    if args.fake:
        start = ({axis: 1500 for axis in AXES} if not args.fake_start
                 else dict(enumerate(int(value) for value in args.fake_start.split(","))))
        if sorted(start) != list(AXES) or any(not 500 <= pulse <= 2500 for pulse in start.values()):
            print("--fake-start 需要六个 500–2500 的整数。")
            return 2
        axis_map = (load_axis_map(args.calibration, scene.ranges) if args.calibration
                    else synthetic_axis_map(scene.ranges, {axis: 1500 for axis in AXES}))
        link = FakeArm(start)
        port = "emulator"
        print("协议仿真臂：使用合成标定，只用于验证流程，不会驱动真机。")
    elif args.port:
        if not args.yes:
            print("真机运行需要同时给出 --yes。")
            return 2
        axis_map = load_axis_map(args.calibration or CALIBRATION_FILE, scene.ranges)
        link = SerialLink()
        port = args.port
    else:
        print("请选择 --dry-run、--fake 或 --port COMx --yes。")
        return 2

    log = RunLog(args.log_dir, port=port, axis_order=[f"{axis:03d}" for axis in AXES],
                 options=asdict(options), scene=asdict(scene.settings),
                 calibration={f"{axis:03d}": asdict(value) for axis, value in axis_map.calibrations.items()},
                 axis000_feedback_verified=axis_map.axis000_verified,
                 source=str(args.trajectory or args.grasp))
    runner = Sim2Real(link, scene, axis_map, times, targets, options, log, print)
    try:
        if port != "emulator":
            print(f"即将向 {port} 下发 {len(times)} 个路点，运动轴 "
                  + "、".join(f"{axis:03d} {AXIS_NAMES[axis]}" for axis in plan_axes(axis_map, targets)[1])
                  + "。请确认行程内没有障碍，手离开机械臂。")
        runner.connect(port)
        summary = runner.run()
        log.write("summary", **summary)
    except (Abort, OSError, ValueError, RuntimeError) as error:
        print(f"{error}\n{runner.status}\n日志：{log.path}")
        log.write("summary", aborted=True)
        return 1
    except KeyboardInterrupt:
        print(f"已中断。{runner.status}\n日志：{log.path}")
        log.write("summary", aborted=True)
        return 130
    finally:
        log.close()
    print(f"完成 {summary['moved']} 个动作路点，用时 {summary['seconds']} s。")
    print("最大到位偏差（P）：" + "  ".join(f"{axis}={value}" for axis, value in summary["worst_pulse_error"].items()))
    print(f"夹尖偏差（实测回灌仿真，对比轨迹目标）：最大 {summary['tip_error_mm']['max']} mm，"
          f"平均 {summary['tip_error_mm']['mean']} mm")
    print(f"日志：{log.path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
