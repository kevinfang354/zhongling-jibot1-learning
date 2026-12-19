"""Run the host software's own plans on the real arm from the live-tuning window.

The host software (jibot1_vision.py) drives the arm from the Tk main loop: a Step
list from pick_sequence, PickRunner for one step at a time, PositionReader for
feedback, and a stop that resends $DST! until the controller echoes it. Its
previewer (jibot_simulator.py) replays the same Step list in a MuJoCo scene built
from the firmware's own link lengths. This module reuses all of that unchanged and
only adds a tab to the live-tuning window:

* 移动测试   : three hover moves, start -> end -> start. The simulated arm's motion
               is sent to the real arm, and the positions read back from the real arm
               are put back into the simulation (real2sim).
* 抓取 / 取放 : the host's pick or pick-and-place plan, previewed the same way.

No per-axis calibration is involved: the firmware solves $KMS targets, and the
previewer mirrors the same inverse kinematics.
"""

import json
import sys
import time
import tkinter as tk
from dataclasses import replace
from pathlib import Path
from tkinter import messagebox, ttk

import jibot_lab  # noqa: F401  (puts LAB on sys.path)
import jibot_live
import jibot_simulator
import mujoco
import numpy as np
import hold_guard

from console import enable_utf8_console
from jibot1_vision import ArmLink
from joint_mirror import AXES, AXIS_NAMES
from pick_sequence import (PickRunner, PlacePoint, Step, load_profile, pick_command_xy,
                           plan_hover_return, plan_pick, plan_pick_and_place)
from position_reader import PositionReader

PREVIEW_WIDTH, PREVIEW_HEIGHT = 300, 210
RETURN_AXES = (0, 1, 2, 3)
FEEDBACK_AXES = (1, 2, 3)
RETURN_TOLERANCE_PULSE = 15

JOG_SETTINGS = Path(__file__).resolve().parent / "jog_settings.json"
NOMINAL_PULSES_PER_DEG = 2000 / 270
# Which way each servo's pulse count moves when the joint angle in the simulation
# increases. 000-003 are the firmware's own convention, the same one jibot_simulator
# uses to turn pulses into joint angles (a test checks the two agree). 004 is its
# measured calibration, confirmed on the arm. 005 follows the taught open and close
# pulses: more pulse closes the jaws, and closing is a negative angle in the model.
DEFAULT_DIRECTION = {0: -1, 1: +1, 2: +1, 3: +1, 4: +1, 5: -1}
JOG_DURATION_MS = 1000
JOG_FIRST_BASE_MS = 3000
JOG_TOLERANCE_PULSE = 15
JOG_STILL_PULSE = 5


def load_jog_settings():
    settings = {"pulses_per_degree": NOMINAL_PULSES_PER_DEG, "direction": dict(DEFAULT_DIRECTION)}
    try:
        payload = json.loads(JOG_SETTINGS.read_text(encoding="utf-8"))
        pulses_per_degree = float(payload["pulses_per_degree"])
        direction = {int(axis): (1 if int(sign) > 0 else -1)
                     for axis, sign in payload["direction"].items()}
        if not 1 <= pulses_per_degree <= 30 or sorted(direction) != list(AXES):
            raise ValueError("点动设置无效")
    except (OSError, TypeError, KeyError, ValueError):
        return settings
    settings["pulses_per_degree"] = pulses_per_degree
    settings["direction"] = direction
    return settings


def save_jog_settings(settings):
    payload = {"pulses_per_degree": settings["pulses_per_degree"],
               "direction": {f"{axis:03d}": sign for axis, sign in settings["direction"].items()}}
    try:
        JOG_SETTINGS.write_text(json.dumps(payload, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    except OSError:
        pass


class StepPreview(jibot_simulator.Simulation):
    """Replay any Step list in the firmware-geometry scene the previewer builds.

    Simulation itself only accepts a source and a destination cell. This sets up the
    same scene for an arbitrary plan and lets it be played step by step, so the tab
    can follow a real run.
    """

    def __init__(self, profile, steps, block_xy_mm, block_mm, destination="", show_block=True):
        try:
            tiles = (jibot_simulator.tile_geoms(profile, destination)
                     if profile.chessboard is not None else "")
        except ValueError:
            # Edge cells can fall just outside the camera calibration. The tiles are
            # decorative, so the preview goes on without the board.
            tiles = ""
        self.profile = profile
        self.steps = list(steps)
        self.block_side = block_mm / 1000
        self.block_z = block_mm / 2000 + 0.002
        self.model = mujoco.MjModel.from_xml_string(jibot_simulator.scene_xml(tiles, self.block_side))
        self.data = mujoco.MjData(self.model)
        self.tool = self.model.site("tool").id
        self.block = int(self.model.body("block").mocapid[0])
        self.floor = self.model.geom("table").id
        self.focus_y = block_xy_mm[1] / 1000
        if show_block:
            self.data.mocap_pos[self.block] = (*[coordinate / 1000 for coordinate in block_xy_mm], self.block_z)
        else:
            self.data.mocap_pos[self.block] = (0.0, 0.0, -1.0)  # under the table, out of sight
        home = profile.default_pose.joint_pulses if profile.default_pose else jibot_simulator.DEFAULT_PULSES
        self.pulses = np.array(home, dtype=float)
        self.index = 0
        self.carry_offset = None
        self.placed = False
        self.table_contact = False
        self.table_contact_seen = False
        self._start = self.pulses.copy()
        self._target = self.pulses.copy()
        self._durations = np.full(6, 0.001)
        self.set_pose(self.pulses)

    def begin(self, index):
        self.index = index
        self._start = self.pulses.copy()
        self._target, self._durations = self.targets(self.steps[index], self._start)

    def advance(self, fraction):
        self.set_pose(self._start + (self._target - self._start) * fraction)

    def end_step(self):
        self.advance(1.0)
        self.finish_step(self.steps[self.index])
        self.index += 1

    def replay(self, step_s=0.05):
        """Play every step. Returns (one line per step, False if a step is unreachable)."""
        rows = []
        for index, step in enumerate(self.steps):
            try:
                self.begin(index)
            except ValueError as error:
                rows.append(f"{index + 1}. {step.name}  {step.frame.decode()}  不可达：{error}")
                return rows, False
            self.table_contact = False
            lowest = float("inf")
            count = max(1, int(np.ceil(float(self._durations.max()) / step_s)))
            for i in range(1, count + 1):
                self.advance(i / count)
                lowest = min(lowest, float(self.data.site_xpos[self.tool][2]) * 1000)
            self.end_step()
            self.table_contact_seen |= self.table_contact
            note = "桌面接触" if self.table_contact else f"夹尖最低 {lowest:.0f} mm"
            rows.append(f"{index + 1}. {step.name}  {step.frame.decode()}  {note}")
        return rows, True


def resolve_xy(profile, text):
    """A chessboard cell such as D4, or "X,Y" in millimetres, as robot XY in mm."""
    text = text.strip()
    if not text:
        return None
    if "," in text or "，" in text:
        values = [float(value) for value in text.replace("，", ",").split(",")]
        if len(values) != 2:
            raise ValueError("坐标请写成 X,Y（mm）。")
        return np.asarray(values, dtype=float)
    if profile.chessboard is None:
        raise ValueError("配置里没有棋盘登记，请改填 X,Y（mm）。")
    pixel = profile.chessboard.cell_center(text.upper())
    return np.asarray(profile.calibration.map_pixel(*pixel), dtype=float)


def build_move_steps(profile, start_text, end_text, z_mm, duration_ms):
    """A movement test: hover above the start, above the end, and back. No jaw, no descent."""
    start = resolve_xy(profile, start_text)
    end = resolve_xy(profile, end_text)
    if start is None or end is None:
        raise ValueError("请填写起点和终点。")
    if np.allclose(start, end):
        raise ValueError("起点和终点应不同。")
    if not 20 <= duration_ms <= 9999:
        raise ValueError("移动时间须在 20–9999 ms 之间。")
    z = int(round(z_mm))
    if not 0 <= z <= 600:
        raise ValueError("高度 Z 须在 0–600 mm 之间。")
    steps = []
    for name, point in zip(("移到起点上方", "移到终点上方", "回到起点上方"), (start, end, start)):
        x, y = pick_command_xy(profile, point)
        steps.append(Step(name, f"$KMS:{x},{y},{z},{duration_ms}!".encode("ascii"), duration_ms,
                          frozenset(RETURN_AXES), verify_arm=True))
    return steps, start, end


def build_steps(profile, source_text, destination_text):
    """The host's own plan for a pick, or a pick-and-place when a destination is given.

    Returns (steps, profile to use, source XY, destination XY or None, standby step or None).
    """
    source_xy = resolve_xy(profile, source_text)
    if source_xy is None:
        raise ValueError("请填写源格或源坐标。")
    destination_xy = resolve_xy(profile, destination_text)
    if destination_xy is None:
        return plan_pick(profile, source_xy), profile, source_xy, None, None
    if profile.place is None:
        raise ValueError("使用放置格前，请在棋盘上位机「设置放置点」核对放置 Z 和转运 Z。")
    if np.allclose(source_xy, destination_xy):
        raise ValueError("源格和目标格应不同。")
    dest_x, dest_y = map(round, destination_xy)
    target = replace(profile, place=PlacePoint(dest_x, dest_y, profile.place.z, profile.place.transfer_z))
    home = profile.default_pose.joint_pulses if profile.default_pose else jibot_simulator.DEFAULT_PULSES
    standby = plan_hover_return(dict(enumerate(map(int, home[:4]))), 2200, name="回预演起点")
    return plan_pick_and_place(target, source_xy, standby), target, source_xy, destination_xy, standby


def move_text(profile, start, end, rows):
    lines = []
    if profile.y_correction:
        sx, sy = pick_command_xy(profile, start)
        ex, ey = pick_command_xy(profile, end)
        lines.append(f"起点命令 X={sx}, Y={sy} · 终点命令 X={ex}, Y={ey}"
                     f"（含 Y 微调 {profile.y_correction:+d} mm）")
    lines.extend(rows)
    return "\n".join(lines)


def plan_text(profile, source_xy, rows, preview, ok):
    lines = []
    if profile.y_correction:
        _, y = pick_command_xy(profile, source_xy)
        lines.append(f"识别 X={source_xy[0]:.1f}, Y={source_xy[1]:.1f} mm · "
                     f"命令 Y 微调 {profile.y_correction:+d} mm")
    lines.extend(rows)
    if ok:
        if preview.placed:
            result = "物块已移动"
        elif preview.carry_offset is not None:
            result = "模拟夹持对准"
        else:
            result = "模拟夹持未对准"
        if preview.table_contact_seen:
            result += " · 近似模型曾接触桌面"
        lines.append(f"预演：{result}（方块摆在命令坐标）")
    return "\n".join(lines)


class MeasuredPickRunner(PickRunner):
    """PickRunner that keeps the positions it reads back, for the real2sim display."""

    def __init__(self):
        super().__init__()
        self.measured = {}
        self.reads = 0

    def _check_feedback(self, positions, now):
        self.measured = dict(positions)
        self.reads += 1
        return super()._check_feedback(positions, now)


class ExecuteSession:
    """One plan on the arm, driven from the main loop the way VisionApp does it.

    probe      : port open, waiting for the AAA handshake
    read_start : read 000-003 so the simulation starts from the real pose
    run        : PickRunner sends one step at a time and checks echo, arrival and stillness
    verify     : read 000-003 after the run and compare with the standby pose
    stop       : $DST! resent every 0.18 s until the controller echoes it, 1.0 s limit
    """

    def __init__(self, link, steps, *, verify_target=None, on_status=None, on_start=None,
                 on_measured=None, on_finish=None):
        self.link = link
        self.steps = list(steps)
        self.verify_target = verify_target
        self.on_status = on_status
        self.on_start = on_start
        self.on_measured = on_measured
        self.on_finish = on_finish
        self.pick = MeasuredPickRunner()
        self.reader = PositionReader()
        self._reads = 0
        self.phase = "idle"
        self.probe_at = None
        self.probe_deadline = None
        self.stop_deadline = None
        self.next_stop = None
        self.stop_message = ""
        self.status = ""

    @property
    def active(self):
        return self.phase not in ("idle", "done")

    def _say(self, text):
        self.status = text
        if self.on_status is not None:
            self.on_status(text)

    def start(self, port, now):
        self.link.open(port)
        self.phase = "probe"
        self.probe_at = now + 0.8
        self._say(f"{port} 已打开，正在测试…")

    def stop(self, message, now):
        if not self.active:
            return
        if self.phase in ("probe", "read_start"):
            # Nothing has moved yet, so there is no stop echo to wait for.
            try:
                self.link.write(b"$DST!")
            except OSError:
                pass
            self._finish(message, ok=False)
            return
        self.pick.cancel()
        self.reader.cancel()
        self.stop_message = message
        self.stop_deadline = now + 1.0
        self.next_stop = now + 0.18
        self.link.write(b"$DST!")
        self._say("正在发送停止指令，等待主控回显")

    def _finish(self, message, ok):
        self.pick.cancel()
        self.reader.cancel()
        self.link.close()
        self.phase = "done"
        self._say(message)
        if self.on_finish is not None:
            self.on_finish(message, ok)

    def _read(self, now, status):
        self.link.clear()
        self.reader.start(self.link.write, now, axes=RETURN_AXES, diagnostic_retry=True)
        self._say(status)

    def _begin_steps(self, now):
        self.link.clear()
        self.pick.start(self.steps, self.link.write, now)
        self.phase = "run"
        self._say(f"取料步骤：{self.pick.step.name}" if self.pick.step is not None else "没有可执行的步骤")

    def _after_steps(self, now):
        if self.verify_target is None:
            self._finish("坐标动作已发完，请观察实际结果", ok=True)
            return
        self.phase = "verify"
        self._read(now, "正在核对复位后的 000–003 位置")

    def _check_return(self, positions):
        missing = [f"{axis:03d}" for axis in RETURN_AXES if positions.get(axis) is None]
        if missing:
            self._finish(f"已发完复位动作，未读到 {'、'.join(missing)}，请核对实物。", ok=True)
        elif any(abs(positions[axis] - self.verify_target[axis]) > RETURN_TOLERANCE_PULSE
                 for axis in RETURN_AXES):
            self._finish("复位后回读与起点有偏差，请核对实物。", ok=True)
        else:
            self._finish("已复位到起点 · 四轴回读已核对 · 坐标动作已发完，请观察实际结果", ok=True)

    def tick(self, now):
        if not self.active:
            return
        try:
            for event in self.link.events():
                if event == b"#255PDST!" and self.stop_deadline is not None:
                    self.stop_deadline = None
                    self._finish(self.stop_message + " · 已收到停止指令回显", ok=False)
                    return
                if self.stop_deadline is not None:
                    continue
                if event == b"Jibot1 HAL ready":
                    self.reader.cancel()
                    if self.phase in ("run", "verify"):
                        self.stop("主控重新启动", now)
                        continue
                    if self.probe_deadline is not None:
                        self.probe_deadline = None
                        self.probe_at = now + 0.8
                    self._say("收到主控启动提示，请确认姿态")
                    continue
                if event == b"@TRAJ_BUSY!":
                    self.reader.cancel()
                    if self.phase in ("run", "verify"):
                        self.stop("主控正在录制或回放", now)
                    else:
                        self._finish("主控正在录制或回放，请停稳后重试", ok=False)
                        return
                    continue
                if self.phase == "run" and self.pick.active:
                    self.pick.on_event(event, now)
                elif self.phase in ("read_start", "verify") and self.reader.active:
                    self.reader.on_event(event, now)
                elif event == b"AAA" and self.probe_deadline is not None:
                    self.probe_deadline = None
                    self.phase = "read_start"
                    self._read(now, "正在读取真机起点 000–003")
            if self.phase == "probe" and self.probe_at is not None and now >= self.probe_at:
                self.link.clear()
                self.link.write(b"$GETA!")
                self.probe_at = None
                self.probe_deadline = now + 2.0
            if self.probe_deadline is not None and now >= self.probe_deadline:
                self._finish("未收到 AAA，请检查端口和固件", ok=False)
                return
            if self.phase == "read_start":
                positions = self.reader.tick(self.link.write, now)
                if positions is not None:
                    try:
                        hold_guard.require([positions])
                        q = np.array([positions[j] for j in RETURN_AXES] + [1500, 1500])
                        path = [q]
                        for step in self.steps:
                            q, _ = jibot_simulator.Simulation.targets(None, step, q)
                            path.append(q)
                        hold_guard.require(path)
                    except (ValueError, KeyError) as error:
                        self._finish(f"路径预检失败：{error}", ok=False)
                        return
                    if self.on_start is not None:
                        self.on_start(positions)
                    self._begin_steps(now)
            if self.phase == "run" and self.pick.active:
                # Keep the step and its echoed targets: a finished step is replaced
                # inside tick() before the read-back can be reported.
                before = self.pick.step
                commanded = dict(self.pick.echo_positions)
                self.pick.tick(self.link.write, now)
                if self.pick.reads != self._reads:
                    self._reads = self.pick.reads
                    if self.on_measured is not None:
                        self.on_measured(self.pick.measured, commanded, before)
                if not self.pick.active:
                    self._after_steps(now)
                elif before is not self.pick.step:
                    self._say(f"取料步骤：{self.pick.step.name}")
            if self.phase == "verify":
                positions = self.reader.tick(self.link.write, now)
                if positions is not None:
                    self._check_return(positions)
            if self.stop_deadline is not None:
                if now >= self.stop_deadline:
                    self._finish("未收到停止回显，如机械臂仍在动请用电源开关停机", ok=False)
                elif now >= self.next_stop:
                    self.link.write(b"$DST!")
                    self.next_stop = now + 0.18
        except RuntimeError as error:
            # PickRunner reports a rejected step, a missing echo or an outside stop this way.
            self.stop(str(error), now)
        except OSError:
            self._finish("串口中断，如机械臂仍在动，请用电源开关停机", ok=False)


class JogLink:
    """Own the serial port for relative joint moves, driven from the main loop.

    A move is: read the servo's current pulse, add the requested amount, send one
    position frame, wait for its echo, then read the servo back twice to confirm it
    arrived and is still. No calibration is involved; the pulse-per-degree figure is
    the servo's own, the same one the firmware uses.

    probe  : port open, waiting for the AAA handshake
    ready  : connected and idle
    read   : reading the servo's current position
    send   : frame written, waiting for its echo
    settle : waiting for the move to finish
    verify : first read-back;  still: pause;  then the second read-back
    stop   : $DST! resent every 0.18 s until the controller echoes it
    sync   : after a stop, read where the servo actually is
    """

    def __init__(self, link, *, on_status=None, on_sent=None, on_result=None, on_lost=None):
        self.link = link
        self.on_status = on_status
        self.on_sent = on_sent
        self.on_result = on_result
        self.on_lost = on_lost
        self.reader = PositionReader()
        self.phase = "idle"
        self.probe_at = None
        self.probe_deadline = None
        self.stop_deadline = None
        self.next_stop = None
        self.stop_message = ""
        self.axis = None
        self.pending = None
        self.start = None
        self.target = None
        self.duration = 0
        self.frame = b""
        self.echo_seen = False
        self.first = None
        self.deadline = 0.0
        self.moving = False
        self.confirmed = set()
        self.status = ""

    @property
    def connected(self):
        return self.phase not in ("idle", "closed")

    @property
    def ready(self):
        return self.phase == "ready"

    def _say(self, text):
        self.status = text
        if self.on_status is not None:
            self.on_status(text)

    def connect(self, port, now):
        self.link.open(port)
        self.phase = "probe"
        self.probe_at = now + 0.8
        self._say(f"{port} 已打开，正在测试…")

    def close(self):
        self.reader.cancel()
        self.link.close()
        self.phase = "closed"

    def move(self, axis, delta_pulses, duration_ms, now):
        if self.phase != "ready":
            return False
        self.axis, self.pending = int(axis), (int(delta_pulses), int(duration_ms))
        self.link.clear()
        axes = tuple(dict.fromkeys((*hold_guard.PITCH, self.axis)))
        self.reader.start(self.link.write, now, axes=axes, diagnostic_retry=self.axis == 0,
                          verified_axis000=True)
        self.phase = "read"
        self._say(f"正在读取 {self.axis:03d} 的当前位置…")
        return True

    def _read_position(self, now):
        # The base answers a position read with a special packet instead of the
        # standard one, so it is read through the bus diagnostic and that packet
        # is taken as its position.
        self.reader.start(self.link.write, now, axis=self.axis, diagnostic_retry=self.axis == 0,
                          verified_axis000=True)

    def stop(self, message, now):
        if not self.connected:
            return
        self.reader.cancel()
        self.stop_message = message
        self.stop_deadline = now + 1.0
        self.next_stop = now + 0.18
        self.link.write(b"$DST!")
        self.phase = "stop"
        self._say("正在发送停止指令，等待主控回显")

    def _lost(self, message):
        self.reader.cancel()
        self.link.close()
        self.phase = "closed"
        self._say(message)
        if self.on_lost is not None:
            self.on_lost(message)

    def _report(self, ok, message, measured=None):
        self.phase = "ready"
        self.first = None
        if ok:
            self.confirmed.add(self.axis)
        if self.on_result is not None:
            self.on_result(ok, self.axis, self.start, self.target, measured, message)
        if not ok:
            self._say(message)

    def _send(self, now, current):
        delta, duration = self.pending
        if current is None:
            self._report(False, f"{self.axis:03d} 未读到位置，未发送。")
            return
        self.start = current
        target = int(round(current + delta))
        if not 500 <= target <= 2500:
            self._report(False, f"{self.axis:03d} 目标 P{target} 超出舵机范围 500–2500，未发送。")
            return
        self.target, self.duration = target, duration
        self.frame = f"#{self.axis:03d}P{target:04d}T{duration:04d}!".encode("ascii")
        self.link.clear()
        self.link.write(self.frame)
        self.echo_seen = False
        self.deadline = now + 1.2
        self.phase = "send"
        self.moving = True
        self._say(f"{self.axis:03d}：P{current} → P{target}，等待回显…")
        if self.on_sent is not None:
            self.on_sent(self.axis, current, target)

    def _verify(self, now):
        self.link.clear()
        self._read_position(now)
        self.phase = "verify"

    def _checked(self, measured, now):
        if self.phase == "sync":
            self.moving = False
            self._report(False, self.stop_message + " · 已收到停止指令回显", measured)
            return
        if self.first is None:
            self.first = measured
            if measured is None:
                self.stop(f"{self.axis:03d} 未回读位置", now)
            elif abs(measured - self.target) > JOG_TOLERANCE_PULSE:
                self.stop(f"{self.axis:03d} 未到位，指令 P{self.target}，实测 P{measured}", now)
            else:
                self.phase = "still"
                self.deadline = now + 0.15
            return
        self.moving = False
        if measured is None or abs(measured - self.first) > JOG_STILL_PULSE:
            self.stop(f"{self.axis:03d} 仍在移动，P{self.first} → P{measured}", now)
            return
        self._report(True, "", measured)

    def _after_stop(self, now):
        if self.moving and self.axis is not None:
            self.link.clear()
            self.reader.start(self.link.write, now, axis=self.axis)
            self.phase = "sync"
            self._say(self.stop_message + " · 已收到停止指令回显，正在读取位置")
        else:
            self.moving = False
            self.phase = "ready"
            self._say(self.stop_message + " · 已收到停止指令回显")

    def tick(self, now):
        if not self.connected:
            return
        try:
            for event in self.link.events():
                if event == b"#255PDST!" and self.stop_deadline is not None:
                    self.stop_deadline = None
                    self._after_stop(now)
                    continue
                if self.stop_deadline is not None:
                    continue
                if event == b"Jibot1 HAL ready":
                    self.reader.cancel()
                    if self.phase in ("send", "settle", "verify", "still"):
                        self.stop("主控重新启动", now)
                    elif self.phase == "probe":
                        self.probe_deadline = None
                        self.probe_at = now + 0.8
                    else:
                        self.phase = "ready"
                        self._say("收到主控启动提示，请确认姿态")
                    continue
                if event == b"@TRAJ_BUSY!":
                    self.reader.cancel()
                    if self.phase in ("send", "settle", "verify", "still"):
                        self.stop("主控正在录制或回放", now)
                    else:
                        self.phase = "ready"
                        self._say("主控正在录制或回放，请停稳后重试")
                    continue
                if event == b"AAA" and self.probe_deadline is not None:
                    self.probe_deadline = None
                    self.phase = "ready"
                    self._say("点动已连接。选中关节后点 ±1° 先确认方向。")
                elif self.phase == "send" and event == self.frame:
                    self.echo_seen = True
                elif self.phase in ("read", "verify", "still", "sync") and self.reader.active:
                    self.reader.on_event(event, now)
            if self.phase == "probe":
                if self.probe_at is not None and now >= self.probe_at:
                    self.link.clear()
                    self.link.write(b"$GETA!")
                    self.probe_at = None
                    self.probe_deadline = now + 2.0
                elif self.probe_deadline is not None and now >= self.probe_deadline:
                    self._lost("未收到 AAA，请检查端口和固件")
                    return
            if self.phase == "read":
                positions = self.reader.tick(self.link.write, now)
                if positions is not None:
                    try:
                        if not 500 <= positions[self.axis] + self.pending[0] <= 2500:
                            raise ValueError("目标超出舵机范围 500–2500")
                        hold_guard.require([positions, {**positions, self.axis:
                                             positions[self.axis] + self.pending[0]}])
                    except (ValueError, TypeError, KeyError) as error:
                        self._report(False, f"点动预检失败：{error}")
                        return
                    self._send(now, positions[self.axis])
            elif self.phase == "send":
                if self.echo_seen:
                    self.phase = "settle"
                    self.deadline = now + self.duration / 1000 + 0.25
                elif now >= self.deadline:
                    self.stop(f"{self.axis:03d} 没有收到动作回显", now)
            elif self.phase in ("settle", "still") and now >= self.deadline:
                self._verify(now)
            elif self.phase in ("verify", "sync"):
                positions = self.reader.tick(self.link.write, now)
                if positions is not None:
                    self._checked(positions[self.axis], now)
            if self.stop_deadline is not None:
                if now >= self.stop_deadline:
                    self.stop_deadline = None
                    self.moving = False
                    self._report(False, self.stop_message + " · 未收到停止回显，如机械臂仍在动请用电源开关停机")
                elif now >= self.next_stop:
                    self.link.write(b"$DST!")
                    self.next_stop = now + 0.18
        except OSError as error:
            self._lost(f"串口中断，如机械臂仍在动，请用电源开关停机。{error}")


class _Executing:
    """Stands in for a replay so the base window locks its controls during a run.

    While it is in place the scene follows the sliders, which is what lets the
    simulation show a joint move that the jog or the session has commanded.
    """

    def __init__(self, targets):
        self.targets = targets

    def apply(self, scene):
        scene.set_targets(self.targets())

    def finished(self, scene):
        return False


class ExecutingApp(jibot_live.LiveApp):
    def __init__(self, root, link=None, arm_link=None, profile_loader=None):
        self.session = None
        self.jog_link = None
        self.jog_settings = load_jog_settings()
        self.jog_candidate = None
        self.jog_sim = None
        self.arm_link_factory = arm_link
        self.profile_loader = profile_loader or load_profile
        self.execute_hold = _Executing(lambda: [var.get() for var in self.axis_values])
        self.preview = None
        self.steps = []
        self.standby = None
        self.render = None
        self.camera = None
        self.photo = None
        self.preview_index = -1
        self.step_started = 0.0
        self.worst_pulse_error = 0
        super().__init__(root, link)

    def build(self):
        super().build()
        self.build_execute_panel(self.tabs)
        self.build_jog_panel()

    def make_link(self):
        return self.arm_link_factory() if self.arm_link_factory is not None else ArmLink()

    # --- shims into the base window ---------------------------------------
    def tick(self):
        if self.session is not None:
            now = time.monotonic()
            self.session.tick(now)
            if self.session is not None and self.session.phase == "run":
                self.animate_preview(now)
        if self.jog_link is not None:
            self.jog_link.tick(time.monotonic())
        self.update_jog_controls()
        super().tick()

    def stop(self):
        if self.session is not None:
            try:
                self.session.stop("已发送停止指令", time.monotonic())
            except OSError as error:
                self.finish_execute(f"停止指令发送失败，请检查真机是否已停住：{error}", False)
            return
        if self.jog_link is not None:
            try:
                self.jog_link.stop("已发送停止指令", time.monotonic())
            except OSError as error:
                self.leave_jog(f"停止指令发送失败，请检查真机是否已停住：{error}")
            return
        super().stop()

    def close(self):
        if self.session is not None:
            self.closing = True
            try:
                self.session.stop("窗口正在关闭", time.monotonic())
            except OSError:
                self.finish_execute("窗口正在关闭", False)
            return
        if self.jog_link is not None:
            self.closing = True
            self.leave_jog()
            return
        super().close()

    def finish_close(self):
        if self.render is not None:
            self.render.close()
            self.render = None
        super().finish_close()

    # --- panel --------------------------------------------------------------
    def build_execute_panel(self, tabs):
        panel = ttk.Frame(tabs, style="Panel.TFrame", padding=(12, 10))
        tabs.add(panel, text="真机执行")
        panel.columnconfigure(0, weight=1)
        try:
            hover = self.profile_loader().hover
        except (OSError, TypeError, KeyError, ValueError):
            hover = 50
        self.execute_mode = tk.StringVar(value="move")
        modes = ttk.Frame(panel, style="Panel.TFrame")
        modes.grid(row=0, column=0, sticky="ew", pady=(0, 6))
        modes.columnconfigure((0, 1), weight=1)
        for column, (value, text) in enumerate((("move", "移动测试"), ("pick", "抓取 / 取放"))):
            radio = ttk.Radiobutton(modes, text=text, value=value, variable=self.execute_mode,
                                    style="Axis.TRadiobutton")
            radio.grid(row=0, column=column, sticky="ew", padx=2)
            self.locked.append(radio)

        def field_frame(fields):
            frame = ttk.Frame(panel, style="Panel.TFrame")
            frame.columnconfigure(1, weight=1)
            variables = {}
            for row, (key, label, default, unit) in enumerate(fields):
                value = tk.StringVar(value=default)
                variables[key] = value
                ttk.Label(frame, text=label, style="Panel.TLabel").grid(row=row, column=0, sticky="w", pady=4)
                entry = ttk.Entry(frame, textvariable=value, width=9)
                entry.grid(row=row, column=1, sticky="ew", padx=8)
                self.locked.append(entry)
                ttk.Label(frame, text=unit, style="Panel.Muted.TLabel").grid(row=row, column=2)
            frame.grid(row=1, column=0, sticky="ew")
            return frame, variables

        self.move_frame, self.move_fields = field_frame((
            ("source", "起点（棋盘格或 X,Y）", "D4", ""),
            ("destination", "终点（棋盘格或 X,Y）", "F5", ""),
            ("z", "高度 Z", str(hover), "mm"),
            ("duration", "移动时间", "4000", "ms")))
        self.pick_frame, self.pick_fields = field_frame((
            ("source", "源（棋盘格或 X,Y）", "D4", ""),
            ("destination", "放置（留空只抓取）", "", ""),
            ("side", "方块边长", "30", "mm")))
        self.pick_frame.grid_remove()
        self.execute_mode.trace_add("write", self.show_mode_fields)

        actions = ttk.Frame(panel, style="Panel.TFrame")
        actions.grid(row=2, column=0, sticky="ew", pady=(6, 0))
        actions.columnconfigure((0, 1, 2), weight=1)
        self.button(actions, "仿真预检", self.preview_execute, 0, 0, lock=True, style="Compact.TButton")
        self.button(actions, "真机执行", self.start_execute, 0, 1, lock=True, style="Start.TButton")
        self.button(actions, "停止", self.stop, 0, 2, style="Stop.TButton")
        self.preview_label = ttk.Label(panel)
        self.preview_label.grid(row=3, column=0, pady=(8, 4))
        self.execute_message = tk.StringVar(
            value="移动测试：仿真里的机械臂移到哪，真机就移到哪；真机读回的位置再放回仿真。")
        ttk.Label(panel, textvariable=self.execute_message, style="Panel.Muted.TLabel",
                  wraplength=300).grid(row=4, column=0, sticky="ew")

    def show_mode_fields(self, *_):
        if self.execute_mode.get() == "move":
            self.pick_frame.grid_remove()
            self.move_frame.grid()
        else:
            self.move_frame.grid_remove()
            self.pick_frame.grid()

    def draw_preview(self):
        if self.preview is None:
            return
        if self.render is None:
            self.render = mujoco.Renderer(self.preview.model, height=PREVIEW_HEIGHT, width=PREVIEW_WIDTH)
            self.camera = mujoco.MjvCamera()
            self.camera.azimuth = 144
            self.camera.elevation = -39
            self.camera.distance = 0.61
            self.camera.lookat[:] = (0, self.preview.focus_y - 0.04, 0.095)
        self.render.update_scene(self.preview.data, camera=self.camera)
        rgb = self.render.render()
        ppm = f"P6\n{PREVIEW_WIDTH} {PREVIEW_HEIGHT}\n255\n".encode("ascii") + rgb.tobytes()
        self.photo = tk.PhotoImage(data=ppm, format="PPM")
        self.preview_label.configure(image=self.photo)

    # --- plan ---------------------------------------------------------------
    def prepare(self):
        """Build the plan for the current mode and replay it in the firmware-geometry scene."""
        profile = self.profile_loader()
        if self.execute_mode.get() == "move":
            fields = self.move_fields
            steps, start, end = build_move_steps(
                profile, fields["source"].get(), fields["destination"].get(),
                float(fields["z"].get()), int(fields["duration"].get()))
            sx, sy = pick_command_xy(profile, start)
            ex, ey = pick_command_xy(profile, end)
            preview = StepPreview(profile, steps, ((sx + ex) / 2, (sy + ey) / 2), 30, show_block=False)
            rows, ok = preview.replay()
            text = move_text(profile, start, end, rows)
            standby = None
        else:
            fields = self.pick_fields
            destination = fields["destination"].get().strip().upper()
            block_mm = float(fields["side"].get())
            if not 1 <= block_mm <= 60:
                raise ValueError("方块边长须在 1–60 mm 内。")
            steps, used, source_xy, _, standby = build_steps(profile, fields["source"].get(), destination)
            preview = StepPreview(used, steps, pick_command_xy(used, source_xy), block_mm, destination)
            rows, ok = preview.replay()
            text = plan_text(used, source_xy, rows, preview, ok)
        self.set_preview(preview, steps, standby)
        return text, ok

    def set_preview(self, preview, steps, standby):
        """Switch to a newly built preview scene, releasing the renderer of the old one."""
        if self.render is not None:
            self.render.close()
            self.render = None
        self.preview, self.steps, self.standby = preview, steps, standby
        self.preview_index = -1

    def preview_execute(self):
        try:
            text, _ = self.prepare()
        except (OSError, TypeError, KeyError, ValueError, RuntimeError) as error:
            self.execute_message.set(str(error))
            return
        self.execute_message.set(text)
        self.draw_preview()

    def execute_blocker(self):
        if self.session is not None:
            return "真机执行已在进行。"
        if self.jog_link is not None:
            return "请先断开「关节点动」。"
        if not self.mirror.ready or self.mirror.link.device is None:
            return "请先在「真机串口」连接机械臂。"
        if (self.mirror.moving or self.mirror.stop_deadline is not None
                or self.mirror.probe_deadline is not None or self.mirror.reader.active):
            return "请等待当前的真机动作或位置读取结束。"
        if self.replay is not None or self.grasp is not None:
            return "请先结束仿真预演或抓取预演。"
        if self.calibration_window is not None:
            return "请先关闭标定窗口。"
        if self.trial is not None:
            return "请先保存并停止记录。"
        if self.scene.movable_block:
            return "请先在「抓取」页返回原场景。"
        return None

    # --- run ----------------------------------------------------------------
    def start_execute(self):
        blocker = self.execute_blocker()
        if blocker:
            self.execute_message.set(blocker)
            return
        try:
            text, ok = self.prepare()
        except (OSError, TypeError, KeyError, ValueError, RuntimeError) as error:
            self.execute_message.set(str(error))
            return
        self.execute_message.set(text)
        self.draw_preview()
        if not ok:
            self.execute_message.set(text + "\n有步骤不可达，未发送任何指令。")
            return
        if self.execute_mode.get() == "move":
            instructions = ("机械臂会依次移到起点上方、终点上方，再回到起点上方。\n"
                            "全程不下降、不动夹爪。请确认路径内无人，手离开机械臂。")
        else:
            instructions = ("夹爪会先在原地张开。请确认张开空间足够、夹爪朝向已调好、"
                            "路径内无人且目标静止，手离开机械臂。")
        if not messagebox.askokcancel("真机执行", f"{text}\n\n{instructions}", parent=self.root):
            return
        port = self.port.get()
        # Hand the serial port over: the mirror stays disconnected until the run ends.
        self.mirror.disconnect()
        self.mirror.status = "真机执行中，串口由「真机执行」页占用。"
        link = self.make_link()
        verify = dict(enumerate(self.standby.joint_pulses)) if self.standby is not None else None
        self.worst_pulse_error = 0
        self.session = ExecuteSession(
            link, self.steps, verify_target=verify, on_status=self.execute_message.set,
            on_start=self.show_start, on_measured=self.show_measured, on_finish=self.finish_execute)
        self.replay = self.execute_hold
        try:
            self.session.start(port, time.monotonic())
        except (OSError, ValueError) as error:
            self.finish_execute(f"串口打开失败，关闭占用串口的其他上位机后重试。{error}", False)

    def animate_preview(self, now):
        """Follow the running step in the preview, as the previewer animates a plan."""
        step = self.session.pick.step
        if step is None or self.preview is None:
            return
        index = next((i for i, candidate in enumerate(self.steps) if candidate is step), None)
        if index is None:
            return
        if index != self.preview_index:
            self.preview_index = index
            self.step_started = now
            try:
                self.preview.begin(index)
            except ValueError:
                return
        fraction = min(1.0, (now - self.step_started) / max(step.duration / 1000, 1e-3))
        self.preview.advance(fraction)
        self.draw_preview()

    def show_start(self, positions):
        """real2sim: begin the simulation from the pose the real arm is in."""
        self.show_pulses(positions)
        self.execute_message.set("已读取真机起点：" + " ".join(
            f"{axis:03d}=P{positions.get(axis)}" for axis in RETURN_AXES))

    def show_measured(self, measured, commanded, step):
        """real2sim: after each read-back, put the measured servo positions into the simulation."""
        self.show_pulses(measured, commanded)
        index = next((i for i, candidate in enumerate(self.steps) if candidate is step), 0)
        parts = []
        for axis in FEEDBACK_AXES:
            target, actual = commanded.get(axis), measured.get(axis)
            if target is None or actual is None:
                continue
            self.worst_pulse_error = max(self.worst_pulse_error, abs(actual - target))
            parts.append(f"{axis:03d} {target}/{actual}")
        self.execute_message.set(f"步骤 {index + 1}/{len(self.steps)} {step.name}  指令/实测 P  "
                                 + "  ".join(parts)
                                 + f"  最大偏差 {self.worst_pulse_error} P")

    def show_pulses(self, positions, fallback=None):
        if self.preview is None:
            return
        pulses = np.array(self.preview.pulses, dtype=float)
        for axis in RETURN_AXES:
            value = positions.get(axis)
            if value is None and fallback is not None:
                value = fallback.get(axis)
            if value is not None:
                pulses[axis] = value
        self.preview.set_pose(pulses)
        self.draw_preview()

    def finish_execute(self, message, ok):
        self.session = None
        self.replay = None
        if ok:
            message += f"\n全程最大到位偏差 {self.worst_pulse_error} P（上位机容差 15 P）"
        self.execute_message.set(message)
        self.trial_status.set("真机执行已结束，详见「真机执行」页。")
        if self.closing:
            self.mirror.disconnect()
        else:
            self.connect()

    # --- jog ----------------------------------------------------------------
    def build_jog_panel(self):
        """A row of jog buttons under the joint selector of the 工作台 tab."""
        frame = ttk.Frame(self.quick_panel, style="Panel.TFrame")
        frame.grid(row=11, column=0, columnspan=3, sticky="ew", pady=(8, 0))
        frame.columnconfigure((0, 1, 2, 3), weight=1)
        ttk.Separator(frame).grid(row=0, column=0, columnspan=4, sticky="ew", pady=(0, 5))
        ttk.Label(frame, text="关节点动（免标定）", style="Panel.Title.TLabel").grid(
            row=1, column=0, columnspan=4, sticky="w", pady=(0, 3))
        self.jog_connect = ttk.Button(frame, text="连接点动", command=self.toggle_jog,
                                      style="Compact.TButton")
        self.jog_connect.grid(row=2, column=0, sticky="ew", padx=2, pady=2)
        self.jog_buttons = []
        for column, (delta, text) in enumerate(((-5, "−5°"), (-1, "−1°"), (1, "+1°"), (5, "+5°")), start=1):
            button = ttk.Button(frame, text=text, command=lambda delta=delta: self.jog(delta),
                                style="Compact.TButton")
            button.grid(row=2, column=column, sticky="ew", padx=2, pady=2)
            self.jog_buttons.append(button)
        options = ttk.Frame(frame, style="Panel.TFrame")
        options.grid(row=3, column=0, columnspan=4, sticky="ew", pady=(2, 0))
        ttk.Label(options, text="每度 P", style="Panel.TLabel").grid(row=0, column=0, padx=(2, 4))
        self.jog_ppd = tk.StringVar(value=f"{self.jog_settings['pulses_per_degree']:.2f}")
        ttk.Entry(options, textvariable=self.jog_ppd, width=6).grid(row=0, column=1)
        self.jog_reverse = tk.BooleanVar()
        ttk.Checkbutton(options, text="反向", variable=self.jog_reverse,
                        command=self.toggle_jog_reverse).grid(row=0, column=2, padx=8)
        self.jog_axis_label = tk.StringVar()
        ttk.Label(options, textvariable=self.jog_axis_label, style="Panel.Muted.TLabel").grid(
            row=0, column=3, sticky="e")
        self.jog_status = tk.StringVar(value="未连接。连接后选中关节，先点 ±1° 确认方向。")
        ttk.Label(frame, textvariable=self.jog_status, style="Panel.Muted.TLabel", wraplength=308).grid(
            row=4, column=0, columnspan=4, sticky="ew", pady=(4, 0))

    def update_jog_controls(self):
        connected = self.jog_link is not None
        ready = connected and self.jog_link.ready
        self.jog_connect.configure(text="断开点动" if connected else "连接点动")
        self.jog_connect.state(["!disabled"] if self.session is None else ["disabled"])
        for button in self.jog_buttons:
            button.state(["!disabled"] if ready else ["disabled"])
        axis = self.quick_axis.get()
        self.jog_axis_label.set(f"{axis:03d} {AXIS_NAMES[axis]}")
        self.jog_reverse.set(self.jog_settings["direction"][axis] < 0)

    def toggle_jog_reverse(self):
        axis = self.quick_axis.get()
        self.jog_settings["direction"][axis] *= -1
        save_jog_settings(self.jog_settings)
        self.jog_status.set(f"{axis:03d} {AXIS_NAMES[axis]}：仿真角增大时，舵机脉宽现在"
                            f"{'减小' if self.jog_settings['direction'][axis] < 0 else '增大'}。")

    def jog_blocker(self):
        if self.session is not None:
            return "真机执行或抓取预演进行中。"
        if not self.mirror.ready or self.mirror.link.device is None:
            return "请先在「真机串口」连接机械臂。"
        if (self.mirror.moving or self.mirror.stop_deadline is not None
                or self.mirror.probe_deadline is not None or self.mirror.reader.active):
            return "请等待当前的真机动作或位置读取结束。"
        if self.replay is not None or self.grasp is not None:
            return "请先结束仿真预演或抓取预演。"
        if self.calibration_window is not None:
            return "请先关闭标定窗口。"
        if self.trial is not None:
            return "请先保存并停止记录。"
        if self.scene.movable_block:
            return "请先在「抓取」页返回原场景。"
        return None

    def toggle_jog(self):
        if self.jog_link is not None:
            if self.jog_link.phase not in ("ready", "probe"):
                self.jog_status.set("正在移动。等动作结束，或先点「停止真机」。")
                return
            self.leave_jog("已断开关节点动。")
            return
        blocker = self.jog_blocker()
        if blocker:
            self.jog_status.set(blocker)
            return
        # Hand the serial port over: the mirror stays disconnected until jog ends.
        self.mirror.disconnect()
        self.mirror.status = "关节点动中，串口由点动占用。"
        self.jog_link = JogLink(self.make_link(), on_status=self.jog_status.set, on_sent=self.jog_sent,
                           on_result=self.jog_result, on_lost=self.jog_lost)
        self.replay = self.execute_hold
        try:
            self.jog_link.connect(self.port.get(), time.monotonic())
        except (OSError, ValueError) as error:
            self.leave_jog(f"串口打开失败，关闭占用串口的其他上位机后重试。{error}")

    def leave_jog(self, message=None):
        if self.jog_link is not None:
            self.jog_link.close()
            self.jog_link = None
        self.replay = None
        if message:
            self.jog_status.set(message)
        if self.closing:
            self.mirror.disconnect()
        else:
            self.connect()

    def jog(self, delta):
        """Move the selected joint by delta degrees: simulation first, then the servo."""
        if self.jog_link is None or not self.jog_link.ready:
            return
        axis = self.quick_axis.get()
        try:
            pulses_per_degree = float(self.jog_ppd.get())
        except ValueError:
            self.jog_status.set("每度 P 须填数字。")
            return
        if not 1 <= pulses_per_degree <= 30:
            self.jog_status.set("每度 P 须在 1 到 30 之间。")
            return
        self.jog_settings["pulses_per_degree"] = pulses_per_degree
        save_jog_settings(self.jog_settings)
        current = np.array([var.get() for var in self.axis_values], dtype=float)
        candidate = current.copy()
        candidate[axis] += delta
        lo, hi = self.scene.ranges[axis]
        if not lo <= candidate[axis] <= hi:
            self.jog_status.set(f"{axis:03d} 在仿真里的范围是 {lo:g}° 到 {hi:g}°，不能再移动。")
            return
        # No collision check here: without a zero offset the simulation's pose is not
        # the arm's pose, so a contact in the model says nothing about the real arm.
        self.jog_candidate = candidate
        step = round(self.jog_settings["direction"][axis] * delta * pulses_per_degree)
        # The base's position comes from a special packet that has not been checked
        # against the real base yet, so its first move is one small, slow step.
        first_base_move = axis == 0 and 0 not in self.jog_link.confirmed
        if first_base_move and abs(delta) > 1:
            self.jog_status.set("000 底座第一次先点 ±1°，确认转动正常后再加大。")
            return
        self.jog_link.move(axis, step, JOG_FIRST_BASE_MS if first_base_move else JOG_DURATION_MS,
                           time.monotonic())

    def jog_sent(self, axis, start, target):
        self.jog_sim = (axis, float(self.axis_values[axis].get()))
        self.set_sliders(self.jog_candidate)

    def jog_result(self, ok, axis, start, target, measured, message):
        """real2sim: the simulation follows the pulse the servo actually reports."""
        if measured is not None and self.jog_sim is not None and start is not None:
            sim_axis, sim_start = self.jog_sim
            lo, hi = self.scene.ranges[sim_axis]
            # pulse change -> degrees, with the same direction the move was sent with
            moved = (self.jog_settings["direction"][sim_axis] * (measured - start)
                     / self.jog_settings["pulses_per_degree"])
            self.axis_values[sim_axis].set(min(hi, max(lo, sim_start + moved)))
        if ok:
            note = "（000 用特殊回包核对，尚未双点验证）" if axis == 0 else ""
            self.jog_status.set(f"{axis:03d} {AXIS_NAMES[axis]}：指令 P{target}，实测 P{measured}，"
                                f"偏差 {abs(measured - target)} P。{note}")
        else:
            self.jog_status.set(message + ("" if measured is None else f" 实测 P{measured}。"))

    def jog_lost(self, message):
        self.leave_jog(message)


if __name__ == "__main__":
    enable_utf8_console()
    root = tk.Tk()
    app = ExecutingApp(root)
    if root.tk.call("tk", "windowingsystem") == "win32":
        root.state("zoomed")
    if "--connect" in sys.argv[1:] and app.port.get():
        root.after_idle(app.connect)
    root.mainloop()
