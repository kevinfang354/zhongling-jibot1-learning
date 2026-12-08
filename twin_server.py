#!/usr/bin/env python3
"""Jibot1 数字孪生上位机.

一个本地网页界面：
  * 左侧 MuJoCo 视口实时显示真机姿态（CAD 模型）；
  * 右侧六轴脉宽控制，直接走 Jibot1 串口协议（与 Zide 上位机同一条链路）；
  * 后台持续回读 001-005 的 PRAD 和 000 的总线特殊回包，仿真跟随真机。

只绑定 127.0.0.1，不对外网开放。真机动作只在用户点击/拖动时下发。
"""

from __future__ import annotations

import argparse
import io
import json
import math
import re
import sys
import threading
import time
import webbrowser
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

BASE = Path(__file__).resolve().parent
sys.path.insert(0, str(BASE))
import jibot_lab  # noqa: E402,F401  (把原项目加入 sys.path)

import xml.etree.ElementTree as ET  # noqa: E402

import mujoco  # noqa: E402
import serial  # noqa: E402
from PIL import Image  # noqa: E402
from serial.tools import list_ports  # noqa: E402

from live_scene import MODEL_XML  # noqa: E402

UI_DIR = BASE / "twin_ui"
SETTINGS_FILE = BASE / "twin_settings.json"
RENDER_W, RENDER_H = 1100, 700
JPEG_QUALITY = 82
HTTP_PORT = 8765
RECORD_INTERVAL_MS = 100
RECORDING_FILE = BASE / "teach_recording.json"

AXIS_NAMES = ("底座", "肩关节", "肘关节", "腕俯仰", "腕旋转", "夹爪")
DEFAULT_POSE = (1500, 2200, 2200, 850, 1500, 1500)
# 总线舵机单轴回读实测约 7 ms；底座 000 只能走 $BUS 诊断，回包约 120 ms。
PRAD_TIMEOUT = 0.12
BUS_TIMEOUT = 0.40
BASE_EVERY_IDLE = 9     # 底座不动时，每 9 圈读一次，把带宽让给 001–005
BASE_EVERY_MOVING = 2   # 底座一动就每 2 圈读一次
BASE_EVERY_START = 6

PRAD_RE = re.compile(r"#(\d{3})P(\d{4})!")
BUS_HEX_RE = re.compile(rb"HEX=([0-9A-Fa-f]+)!")
BASE_RE = re.compile(rb"@000P-P(\d{4})!")


def default_settings() -> dict:
    return {
        "port": "",
        "closed_loop": True,          # 到位后用回读值补偿误差
        "closed_loop_deadband": 4,    # P，残差不超过它就不再补偿
        "closed_loop_max_attempts": 2,
        "home_pose": list(DEFAULT_POSE),   # 可保存的蜷缩/默认姿态
        "axes": {
            "000": {"name": "底座", "sign": -1, "zero": 1500, "ppd": 7.41},
            "001": {"name": "肩关节", "sign": 1, "zero": 1500, "ppd": 7.41},
            "002": {"name": "肘关节", "sign": 1, "zero": 1500, "ppd": 7.41},
            "003": {"name": "腕俯仰", "sign": 1, "zero": 1500, "ppd": 7.41},
            "004": {"name": "腕旋转", "sign": 1, "zero": 1500, "ppd": 8.54},
            "005": {"name": "夹爪", "sign": 1, "zero": 1500, "ppd": 7.41},
        },
        "jaw": {"open": 1240, "closed": 1444, "max_deg": 35.0},
    }


def load_settings() -> dict:
    settings = default_settings()
    if SETTINGS_FILE.is_file():
        try:
            saved = json.loads(SETTINGS_FILE.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            saved = {}
        if isinstance(saved, dict):
            for axis, values in saved.get("axes", {}).items():
                if axis in settings["axes"] and isinstance(values, dict):
                    settings["axes"][axis].update(
                        {k: values[k] for k in ("sign", "zero", "ppd") if k in values})
            for key in ("open", "closed", "max_deg"):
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
            home = saved.get("home_pose")
            if isinstance(home, list) and len(home) == 6:
                settings["home_pose"] = [
                    int(max(500, min(2500, value))) for value in home]
    return settings


def save_settings(settings: dict) -> None:
    SETTINGS_FILE.write_text(json.dumps(settings, ensure_ascii=False, indent=2), encoding="utf-8")


class SharedState:
    """线程之间共享的状态（串口线程写，HTTP/渲染线程读）。"""

    def __init__(self, settings: dict):
        self.lock = threading.Lock()
        self.settings = settings
        self.pulses = {axis: DEFAULT_POSE[axis] for axis in range(6)}
        self.pulse_time = {axis: 0.0 for axis in range(6)}   # 该轴最近一次回读的时刻
        self.pulse_slope = {axis: 0.0 for axis in range(6)}  # P/s，用于帧间外推
        # 底座 000 回读慢且运动时只回 @BUS_BUSY!：指令下发后按 start→target/T
        # 直接驱动仿真，运动结束再用一次实测校正。
        self.base_motion: dict | None = None
        self.base_moving_until = 0.0
        self.ok = {axis: False for axis in range(6)}
        # 拖动示教录制 / 复现状态
        self.playing = False
        self.record_active = False
        self.record_count = 0
        self.record_seconds = 0.0
        self.has_recording = False
        self.saved_points = 0
        self.saved_seconds = 0.0
        self.connected = False
        self.teaching = False
        self.port = ""
        self.handshake = ""
        self.error = ""
        self.latency_ms = 0.0
        self.fps = 0.0
        self.poll_hz = 0.0
        self.log = deque(maxlen=120)

    def add_log(self, text: str, level: str = "info") -> None:
        with self.lock:
            self.log.append({"t": time.strftime("%H:%M:%S"), "text": text, "level": level})

    def snapshot(self) -> dict:
        with self.lock:
            axes = []
            for axis in range(6):
                pulse = self.pulses[axis]
                if axis == 0 and self.base_motion is not None:
                    # 底座指令运动期间的数值也跟画面一致，用轨迹包络。
                    motion = self.base_motion
                    span = max(1e-3, motion["end"] - motion["begin"])
                    u = min(1.0, max(0.0, (time.monotonic() - motion["begin"]) / span))
                    pulse = round(motion["start"]
                                  + (motion["target"] - motion["start"]) * u)
                values = self.settings["axes"][f"{axis:03d}"]
                angle = values["sign"] * (pulse - values["zero"]) / max(0.01, values["ppd"])
                opening = None
                if axis == 5:
                    jaw = self.settings["jaw"]
                    span = jaw["closed"] - jaw["open"]
                    opening = 0.0 if abs(span) < 1e-6 else max(
                        0.0, min(1.0, (jaw["closed"] - pulse) / span))
                axes.append({
                    "id": f"{axis:03d}", "name": AXIS_NAMES[axis], "pulse": pulse,
                    "angle": round(angle, 1), "ok": self.ok[axis], "opening": opening,
                })
            return {
                "connected": self.connected, "teaching": self.teaching,
                "playing": self.playing, "record_active": self.record_active,
                "record_count": self.record_count,
                "record_seconds": round(self.record_seconds, 1),
                "has_recording": self.has_recording,
                "saved_points": self.saved_points,
                "saved_seconds": round(self.saved_seconds, 1),
                "port": self.port, "handshake": self.handshake,
                "error": self.error, "latency_ms": round(self.latency_ms, 1),
                "fps": round(self.fps, 1), "poll_hz": round(self.poll_hz, 1),
                "axes": axes, "settings": self.settings,
                "log": list(self.log)[-14:],
            }


class Bridge(threading.Thread):
    """唯一的串口线程：执行命令、轮询位置，避免多线程争用 COM 口。"""

    def __init__(self, state: SharedState):
        super().__init__(daemon=True, name="jibot-serial")
        self.state = state
        self.device: serial.Serial | None = None
        self.commands: deque = deque()
        self.command_lock = threading.Lock()
        self.stop_event = threading.Event()
        self.fast_axis = None
        self.fast_until = 0.0
        self.priority_axis = 1      # 正在动的轴排到每圈最前面读
        self.base_counter = 0
        self.base_every = BASE_EVERY_START
        self.base_still = 0
        self.poll_count = 0
        self.poll_clock = time.monotonic()
        self.corrections: dict[int, dict] = {}   # 到位后按回读误差补偿
        # 串口掉线自动重连；若掉线时正在示教，重连后按当前位置重新上锁。
        self.want_connected = False
        self.port_hint = ""
        self.reconnect_at = 0.0
        self.reconnect_lock = False
        self.record_points: list[list] = []      # [[t_ms, [p0..p5]], ...]
        self.record_t0 = 0.0
        self.record_last_ms = -RECORD_INTERVAL_MS
        self.playback: dict | None = None
        self.last_recording = self._load_recording()
        with state.lock:
            state.has_recording = len(self.last_recording) >= 2
            state.saved_points = len(self.last_recording)
            if self.last_recording:
                state.saved_seconds = self.last_recording[-1][0] / 1000.0

    # --- 外部接口 ---------------------------------------------------------
    def submit(self, kind: str, **kw) -> None:
        with self.command_lock:
            self.commands.append((kind, kw))

    def shutdown(self) -> None:
        self.stop_event.set()

    # --- 主循环 -----------------------------------------------------------
    def run(self) -> None:
        while not self.stop_event.is_set():
            try:
                if (self.device is None and self.want_connected
                        and time.monotonic() >= self.reconnect_at):
                    self.reconnect_at = time.monotonic() + 2.0
                    self._connect(self.port_hint, quiet=True)
                self._drain_commands()
                if self.device is not None:
                    self._poll_cycle()
            except serial.SerialException as error:
                self._fail(f"串口断开：{error}")
            except Exception as error:  # noqa: BLE001 - 后台线程不能静默死掉
                self._fail(f"串口线程异常：{error}")
            time.sleep(0.002)
        self._close()

    def _drain_commands(self) -> None:
        while True:
            with self.command_lock:
                if not self.commands:
                    return
                kind, kw = self.commands.popleft()
            if kind == "connect":
                self._connect(kw.get("port", ""))
            elif kind == "disconnect":
                self.want_connected = False
                self.reconnect_lock = False
                self._close()
                with self.state.lock:
                    self.state.connected = False
                    self.state.error = ""
                self.state.add_log("已断开串口")
            elif kind == "move":
                self._move(kw["axis"], kw["pulse"], kw["duration"])
            elif kind == "stop":
                self._stop()
            elif kind == "home":
                self._home()
            elif kind == "save_home":
                self._save_home()
            elif kind == "teach":
                self._set_teaching(bool(kw.get("enabled")))
            elif kind == "replay":
                self._start_playback(float(kw.get("speed", 1.0)))
            elif kind == "replay_stop":
                self._cancel_playback("用户停止")
            elif kind == "settings":
                self._apply_settings(kw["settings"])

    # --- 串口 -------------------------------------------------------------
    def _connect(self, port: str, quiet: bool = False) -> None:
        self._close()
        with self.state.lock:
            self.state.connected = False
            self.state.error = ""
        if not port:
            self._fail("没有选择串口", quiet=quiet)
            return
        try:
            device = serial.Serial(port=None, baudrate=115200, timeout=0.02, write_timeout=0.3)
            device.dtr = False
            device.rts = False
            device.port = port
            device.open()
        except Exception as error:  # noqa: BLE001
            self._fail(f"打开 {port} 失败：{error}（Zide 或其他程序可能占用了串口）",
                       quiet=quiet)
            return
        self.device = device
        time.sleep(0.15)
        device.reset_input_buffer()
        device.write(b"$GETA!")
        buf = self._read_until(lambda data: b"AAA" in data, timeout=1.2)
        if b"AAA" not in buf:
            self._fail(f"{port} 没有回应握手（收到 {buf!r}）", quiet=quiet)
            return
        self.corrections.clear()
        with self.state.lock:
            self.state.connected = True
            self.state.teaching = False
            self.state.base_motion = None
            self.state.base_moving_until = 0.0
            self.state.port = port
            self.state.handshake = "AAA"
            self.state.settings["port"] = port
            self.state.error = ""
        save_settings(self.state.settings)
        self.want_connected = True
        self.port_hint = port
        self.reconnect_at = 0.0
        self.state.add_log(
            (f"已自动重连 {port}，握手 AAA" if quiet else f"已连接 {port}，握手 AAA"))
        # 连接后先读一遍全姿态
        for axis in range(1, 6):
            self._read_axis(axis)
        self._read_base()
        self.fast_axis = None
        if self.reconnect_lock:
            self.reconnect_lock = False
            self._lock_pose("掉线重连后恢复扭力")

    def _close(self) -> None:
        self.corrections.clear()
        self._cancel_playback("断开串口")
        if self.device is not None and self.state.teaching:
            try:
                self._lock_pose("断开前恢复扭力")
            except Exception:  # noqa: BLE001 - 关闭时不能再抛出
                pass
        if self.device is not None:
            try:
                self.device.close()
            except Exception:  # noqa: BLE001
                pass
            self.device = None
        with self.state.lock:
            self.state.connected = False
            self.state.teaching = False
            self.state.handshake = ""

    def _fail(self, message: str, quiet: bool = False) -> None:
        if self.state.teaching:
            # 掉线时舵机可能还处于卸力状态，重连成功后要补一次上锁。
            self.reconnect_lock = True
        self._close()
        with self.state.lock:
            self.state.error = message
        if self.want_connected:
            self.reconnect_at = time.monotonic() + 2.0
        if not quiet:
            self.state.add_log(message, "error")

    def _send(self, frame: bytes) -> None:
        if self.device is not None:
            self.device.write(frame)

    def _send_group(self, frames: list[str]) -> None:
        """把多条 # 指令包进 {} 一次发出，避免固件 uart1_get_ok 忙时丢帧。"""
        if self.device is None or not frames:
            return
        self.device.write(("{" + "".join(frames) + "}").encode("ascii"))

    def _read_until(self, predicate, timeout: float) -> bytes:
        deadline = time.monotonic() + timeout
        buf = b""
        device = self.device
        if device is None:
            return buf
        while time.monotonic() < deadline:
            chunk = device.read(max(1, device.in_waiting))
            if chunk:
                buf += chunk
                if predicate(buf):
                    break
        return buf

    def _query(self, frame: bytes, timeout: float, report_latency: bool = True) -> bytes:
        if self.device is None:
            return b""
        self.device.reset_input_buffer()
        started = time.monotonic()
        self.device.write(frame)
        # 回包以 ! 结束（#001P2213!、#005PULK!、@BUS:...!），后面可能跟 \r\n，
        # 不能要求 endswith("!")，否则每次都要等满超时。
        buf = self._read_until(lambda data: b"!" in data, timeout)
        if report_latency:
            with self.state.lock:
                self.state.latency_ms = (time.monotonic() - started) * 1000
        return buf

    def _store_pulse(self, axis: int, pulse: int) -> None:
        """记录回读值、时刻和速度，渲染线程用它把画面外推到当前时刻。"""
        now = time.monotonic()
        with self.state.lock:
            last = self.state.pulse_time[axis]
            old = self.state.pulses[axis]
            if last > 0.0 and now - last > 0.008:
                slope = (pulse - old) / (now - last)
                self.state.pulse_slope[axis] = 0.5 * self.state.pulse_slope[axis] + 0.5 * slope
            self.state.pulses[axis] = pulse
            self.state.pulse_time[axis] = now
            if axis == 0 and abs(pulse - old) >= 1:
                # 底座最近确实在动，渲染端可以放心把外推帽放长。
                self.state.base_moving_until = now + 0.6

    def _read_axis(self, axis: int) -> int | None:
        buf = self._query(f"#{axis:03d}PRAD!".encode("ascii"), PRAD_TIMEOUT)
        match = re.search(rf"#{axis:03d}P(\d{{4}})!".encode("ascii"), buf)
        pulse = int(match.group(1)) if match else None
        with self.state.lock:
            self.state.ok[axis] = pulse is not None
        if pulse is not None:
            self._store_pulse(axis, pulse)
        return pulse

    def _read_base(self) -> int | None:
        buf = self._query(b"$BUS:000!", BUS_TIMEOUT, report_latency=False)
        match = BUS_HEX_RE.search(buf)
        pulse = None
        if match:
            try:
                raw = bytes.fromhex(match.group(1).decode("ascii"))
            except ValueError:
                raw = b""
            found = BASE_RE.search(raw)
            if found:
                pulse = int(found.group(1))
        busy = b"@BUS_BUSY!" in buf
        with self.state.lock:
            if busy and self.state.base_motion is not None:
                # 底座正在按指令运动，位置由轨迹包络给出，不算读取失败。
                self.state.ok[0] = True
            else:
                self.state.ok[0] = pulse is not None
        if pulse is not None:
            now = time.monotonic()
            with self.state.lock:
                motion = self.state.base_motion
                if motion is not None:
                    if now >= motion["end"] - 0.03:
                        # 指令运动已结束，以实测值为准。
                        self.state.base_motion = None
                    else:
                        # 运动中途拿到实测，按它重新锚定剩余轨迹。
                        self.state.base_motion = {
                            "start": float(pulse), "target": motion["target"],
                            "begin": now, "end": motion["end"],
                        }
            self._store_pulse(0, pulse)
        return pulse

    def _poll_cycle(self) -> None:
        now = time.monotonic()
        order = [1, 2, 3, 4, 5]
        # 刚下发的轴、或上一圈动得最多的轴，排在最前面，采样最新。
        if self.fast_axis in order and now < self.fast_until:
            order.remove(self.fast_axis)
            order.insert(0, self.fast_axis)
        elif self.priority_axis in order:
            order.remove(self.priority_axis)
            order.insert(0, self.priority_axis)
        for axis in order:
            if self.stop_event.is_set() or self.device is None:
                return
            with self.state.lock:
                before = self.state.pulses[axis]
            value = self._read_axis(axis)
            if value is not None and abs(value - before) >= 2:
                self.priority_axis = axis
        # 底座只能走 $BUS 慢诊断（约 120 ms）：不动时少读，一动就加密。
        self.base_counter += 1
        if self.base_counter >= self.base_every:
            self.base_counter = 0
            with self.state.lock:
                before = self.state.pulses[0]
            value = self._read_base()
            if value is not None:
                if abs(value - before) >= 2:
                    self.base_every = BASE_EVERY_MOVING
                    self.base_still = 0
                else:
                    self.base_still += 1
                    if self.base_still >= 3:
                        self.base_every = BASE_EVERY_IDLE
        self._service_corrections()
        self._record_sample()
        self._service_playback()
        self.poll_count += 1
        now = time.monotonic()
        elapsed = now - self.poll_clock
        if elapsed >= 1.0:
            with self.state.lock:
                self.state.poll_hz = self.poll_count / elapsed
            self.poll_count = 0
            self.poll_clock = now

    def _service_corrections(self) -> None:
        """到位后读回实际角度，用残差补偿目标，缩小夹爪/底座的移动误差。"""
        if self.device is None:
            return
        if self.state.teaching or not self.state.settings.get("closed_loop", True):
            if self.corrections:
                self.corrections.clear()
            return
        now = time.monotonic()
        deadband = int(self.state.settings.get("closed_loop_deadband", 4))
        max_attempts = int(self.state.settings.get("closed_loop_max_attempts", 2))
        for axis in list(self.corrections):
            item = self.corrections[axis]
            if now < item["due"]:
                continue
            with self.state.lock:
                actual = self.state.pulses[axis]
                last = self.state.pulse_time[axis]
            if now - last > 0.25:
                value = self._read_base() if axis == 0 else self._read_axis(axis)
                if value is None:
                    item["due"] = now + 0.20
                    continue
                actual = value
            target = int(item["target"])
            error = target - actual
            if abs(error) <= deadband:
                if item["attempts"]:
                    self.state.add_log(
                        f"{axis:03d} 闭环到位：目标 {target}，实测 {actual}（残差 {error:+d} P）")
                del self.corrections[axis]
                continue
            if item["attempts"] >= max_attempts:
                self.state.add_log(
                    f"{axis:03d} 闭环结束：目标 {target}，实测 {actual}，"
                    f"残差 {error:+d} P（已补偿 {item['attempts']} 次）", "warn")
                del self.corrections[axis]
                continue
            compensation = max(-80, min(80, error))
            corrected = max(500, min(2500, target + compensation))
            duration = max(180, min(600, abs(error) * 12))
            self.device.reset_input_buffer()
            self.device.write(f"#{axis:03d}P{corrected:04d}T{duration:04d}!".encode("ascii"))
            if axis == 0:
                self._start_base_motion(corrected, duration)
            item["attempts"] += 1
            item["due"] = now + duration / 1000.0 + (0.40 if axis == 0 else 0.20)
            self.state.add_log(
                f"{axis:03d} 闭环校正：目标 {target}，实测 {actual}，"
                f"补偿到 {corrected}（{duration} ms）")
            self.fast_axis = axis
            self.fast_until = now + 2.0

    # --- 动作 -------------------------------------------------------------
    def _base_estimate_locked(self, now: float) -> float:
        """底座当前应该在哪：有指令轨迹就按轨迹插值，否则用最近实测值。"""
        motion = self.state.base_motion
        if motion is not None:
            span = max(1e-3, motion["end"] - motion["begin"])
            u = min(1.0, max(0.0, (now - motion["begin"]) / span))
            return motion["start"] + (motion["target"] - motion["start"]) * u
        return float(self.state.pulses[0])

    def _start_base_motion(self, target: int, duration_ms: int) -> None:
        """底座运动时 $BUS 只回 @BUS_BUSY!，用指令包络驱动仿真，结束后再实测校正。"""
        now = time.monotonic()
        with self.state.lock:
            start = self._base_estimate_locked(now)
            self.state.base_motion = {
                "start": start,
                "target": int(target),
                "begin": now,
                "end": now + duration_ms / 1000.0 + 0.08,
            }
            self.state.base_moving_until = now + duration_ms / 1000.0 + 0.8
        self.base_every = BASE_EVERY_MOVING
        self.base_still = 0
        # 下一圈马上查一次：运动中会立刻回 @BUS_BUSY!，不占时间；运动结束就能拿到实测。
        self.base_counter = self.base_every

    def _move(self, axis: int, pulse: int, duration: int) -> None:
        if self.device is None:
            self.state.add_log("未连接，忽略动作", "warn")
            return
        if self.state.teaching:
            # 位置指令会让舵机重新上锁，示教中禁止从界面下发。
            self.state.add_log("示教中：先点「锁定姿态」再控制舵机", "warn")
            return
        if self.playback is not None:
            self._cancel_playback("手动控制")
        pulse = max(500, min(2500, int(pulse)))
        duration = max(20, min(9999, int(duration)))
        frame = f"#{axis:03d}P{pulse:04d}T{duration:04d}!".encode("ascii")
        self.device.reset_input_buffer()
        self.device.write(frame)
        # 不预写目标值：画面只显示实测位置，避免“先跳到目标再跳回来”。
        if axis == 0:
            self._start_base_motion(pulse, duration)
        self.fast_axis = axis
        self.fast_until = time.monotonic() + 2.5
        if self.state.settings.get("closed_loop", True):
            settle = 0.40 if axis == 0 else 0.20
            self.corrections[axis] = {
                "target": pulse,
                "due": time.monotonic() + duration / 1000.0 + settle,
                "attempts": 0,
            }
        self.state.add_log(f"{axis:03d} → P{pulse}（{duration} ms）")

    def _home(self) -> None:
        if self.device is None:
            return
        self.corrections.clear()
        self._cancel_playback("回默认姿态")
        if self.state.teaching:
            self._lock_pose("回默认姿态前恢复扭力")
        home = self.state.settings.get("home_pose", DEFAULT_POSE)
        if not (isinstance(home, list) and len(home) == 6):
            home = list(DEFAULT_POSE)
        home = [int(max(500, min(2500, pulse))) for pulse in home]
        # 六轴放进同一个 {} 帧：HAL 固件同一时刻只收一帧，逐条连发会丢。
        self._send_group(
            [f"#{axis:03d}P{pulse:04d}T2500!" for axis, pulse in enumerate(home)])
        self._start_base_motion(home[0], 2500)
        self.fast_axis = None
        self.fast_until = 0.0
        if self.state.settings.get("closed_loop", True):
            now = time.monotonic()
            for axis in range(6):
                self.corrections[axis] = {
                    "target": home[axis],
                    "due": now + 2.5 + (0.45 if axis == 0 else 0.25),
                    "attempts": 0,
                }
        self.state.add_log(
            "回到默认姿态（2500 ms）：" + " ".join(str(pulse) for pulse in home))

    def _stop(self) -> None:
        self.corrections.clear()
        self._cancel_playback("急停")
        if self.state.teaching:
            self._lock_pose("急停：已在当前位置恢复扭力")
        with self.state.lock:
            self.state.base_motion = None   # DST 后底座位置以实测为准
        self.base_every = BASE_EVERY_MOVING
        self.base_counter = self.base_every
        self._send(b"$DST!")
        self.state.add_log("急停：已发送 $DST!", "warn")

    # --- 拖动示教 ---------------------------------------------------------
    def _read_all(self) -> dict[int, int | None]:
        """按实测刷新六个轴的位置；底座走慢速总线诊断。"""
        pulses: dict[int, int | None] = {}
        for axis in range(1, 6):
            if self.device is None:
                break
            pulses[axis] = self._read_axis(axis)
        pulses[0] = self._read_base()
        return pulses

    # --- 示教录制 / 复现 ---------------------------------------------------
    def _load_recording(self) -> list[list]:
        try:
            data = json.loads(RECORDING_FILE.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return []
        points = data.get("points") if isinstance(data, dict) else None
        if not isinstance(points, list):
            return []
        cleaned: list[list] = []
        last = -1
        for item in points:
            if not (isinstance(item, list) and len(item) == 2):
                continue
            t_ms, values = item
            if not isinstance(t_ms, (int, float)) or not isinstance(values, list):
                continue
            if len(values) != 6:
                continue
            try:
                pulses = [int(max(500, min(2500, value))) for value in values]
            except (TypeError, ValueError):
                continue
            t_ms = int(max(0, t_ms))
            if t_ms <= last:
                continue
            cleaned.append([t_ms, pulses])
            last = t_ms
        return cleaned

    def _save_recording(self) -> bool:
        if len(self.record_points) < 2:
            return False
        payload = {
            "created": time.strftime("%Y-%m-%d %H:%M:%S"),
            "points": self.record_points,
        }
        try:
            RECORDING_FILE.write_text(
                json.dumps(payload, ensure_ascii=False), encoding="utf-8")
        except OSError as error:
            self.state.add_log(f"保存示教记录失败：{error}", "error")
            return False
        return True

    def _start_recording(self) -> None:
        now = time.monotonic()
        with self.state.lock:
            start = [self.state.pulses[axis] for axis in range(6)]
            self.state.record_active = True
            self.state.record_count = 1
            self.state.record_seconds = 0.0
        self.record_points = [[0, start]]
        self.record_t0 = now
        self.record_last_ms = 0

    def _record_sample(self) -> None:
        with self.state.lock:
            if not self.state.record_active:
                return
        now = time.monotonic()
        t_ms = int((now - self.record_t0) * 1000)
        if t_ms - self.record_last_ms < RECORD_INTERVAL_MS:
            return
        with self.state.lock:
            values = [self.state.pulses[axis] for axis in range(6)]
            self.state.record_count = len(self.record_points) + 1
            self.state.record_seconds = t_ms / 1000.0
        self.record_points.append([t_ms, values])
        self.record_last_ms = t_ms

    def _finish_recording(self, final_values=None) -> None:
        with self.state.lock:
            active = self.state.record_active
        if not active:
            return
        now = time.monotonic()
        t_ms = max(0, int((now - self.record_t0) * 1000))
        if final_values is not None and t_ms > self.record_points[-1][0]:
            self.record_points.append(
                [t_ms, [int(value) for value in final_values]])
        with self.state.lock:
            self.state.record_active = False
        duration = self.record_points[-1][0] / 1000.0 if self.record_points else 0.0
        if len(self.record_points) >= 2 and duration >= 0.3:
            self.last_recording = [list(point) for point in self.record_points]
            saved = self._save_recording()
            with self.state.lock:
                self.state.has_recording = True
                self.state.saved_points = len(self.last_recording)
                self.state.saved_seconds = duration
            self.state.add_log(
                f"示教记录已保存：{len(self.last_recording)} 点 / {duration:.1f} 秒"
                + ("" if saved else "（写文件失败）"), "info")
        else:
            self.state.add_log("示教时间太短，保留上次记录", "warn")
        self.record_points = []
        self.record_last_ms = -RECORD_INTERVAL_MS

    def _set_teaching(self, enabled: bool) -> None:
        """卸掉六个舵机的扭力，让真机可以手拉；再次下发位置即重新上锁。"""
        if self.device is None:
            self.state.add_log("未连接，无法切换示教模式", "warn")
            return
        if enabled:
            if self.state.teaching:
                return
            self._cancel_playback("进入示教")
            self.corrections.clear()
            with self.state.lock:
                self.state.base_motion = None
            self._read_all()
            # 先置位再卸力：中途异常时 _close 会尝试按当前位置重新上锁。
            with self.state.lock:
                self.state.teaching = True
            if self.device is None:
                return
            # 注意：HAL 固件只在组帧里解析位置指令，PULK 这类透传命令
            # 必须逐条发（单帧才会 tx_bus）。控制器会把处理过的帧回显到 USB，
            # 用回显确认每一条都进了主循环，没回显就重发一次。
            delivered = 0
            for axis in range(6):
                if self.device is None:
                    return
                frame = f"#{axis:03d}PULK!"
                for _ in range(2):
                    self.device.reset_input_buffer()
                    self.device.write(frame.encode("ascii"))
                    buf = self._read_until(lambda data: b"!" in data, 0.08)
                    if b"PULK!" in buf:
                        delivered += 1
                        break
                    time.sleep(0.02)
            time.sleep(0.08)
            if self.device is not None:
                self.device.reset_input_buffer()
            self._start_recording()
            self.state.add_log(
                f"示教模式：卸力指令回显 {delivered}/6，正在录制，请用手缓慢拖动机械臂",
                "warn" if delivered < 6 else "info")
        else:
            if not self.state.teaching:
                return
            self._lock_pose("已锁定当前姿态")

    def _lock_pose(self, message: str) -> None:
        """按实测位置重新上锁。每读一轴就立刻锁这一轴，尽量减小目标滞后。"""
        with self.state.lock:
            current = {axis: self.state.pulses[axis] for axis in range(6)}
            self.state.base_motion = None
        pulses = self._read_all()
        locks = []
        for axis in range(6):
            value = pulses.get(axis)
            pulse = int(value if value is not None else current[axis])
            locks.append(f"#{axis:03d}P{pulse:04d}T0400!")
            with self.state.lock:
                self.state.pulses[axis] = pulse
        # 锁定前的实测姿态作为示教记录的最后一帧。
        self._finish_recording(
            [int(pulses.get(axis) if pulses.get(axis) is not None else current[axis])
             for axis in range(6)])
        # 六轴一次成组下发，避免逐条发送被固件丢帧。
        self._send_group(locks)
        with self.state.lock:
            # 全部位置帧发完后才撤掉示教标志；中途失败时 _close 会再试一次。
            self.state.teaching = False
        self.fast_until = time.monotonic() + 1.0
        self.state.add_log(message + "（按实测位置上锁，400 ms）", "warn")

    # --- 复现 -------------------------------------------------------------
    def _start_playback(self, speed: float = 1.0) -> None:
        if self.device is None:
            self.state.add_log("未连接，无法复现示教", "warn")
            return
        if self.state.teaching:
            self.state.add_log("示教中不能复现，请先锁定姿态", "warn")
            return
        points = self.last_recording
        if len(points) < 2:
            self.state.add_log("还没有示教记录，先拖动示教一次", "warn")
            return
        try:
            speed = max(0.25, min(3.0, float(speed)))
        except (TypeError, ValueError):
            speed = 1.0
        self.corrections.clear()
        self.fast_until = 0.0
        start = points[0][1]
        # 先回到录制起点，再按时间轴复现。
        self._send_group(
            [f"#{axis:03d}P{pulse:04d}T1200!" for axis, pulse in enumerate(start)])
        self._start_base_motion(start[0], 1200)
        now = time.monotonic()
        self.playback = {
            "points": points,
            "index": 1,
            "t0": now + 1.2,
            "speed": speed,
            "finish": None,
        }
        with self.state.lock:
            self.state.playing = True
        self.state.add_log(
            f"开始复现示教：{len(points)} 点 / {points[-1][0] / 1000.0:.1f} 秒，"
            f"速度 {speed:g}x")

    def _cancel_playback(self, reason: str) -> None:
        if self.playback is None:
            return
        self.playback = None
        with self.state.lock:
            self.state.playing = False
        self._send(b"$DST!")
        self.state.add_log(f"已停止复现（{reason}）", "warn")

    def _service_playback(self) -> None:
        pb = self.playback
        if pb is None or self.device is None:
            return
        now = time.monotonic()
        points = pb["points"]
        speed = pb["speed"]
        # 每圈最多发一个路点，避免把 {} 帧挤爆固件的单帧缓冲。
        if pb["index"] < len(points):
            t_ms = points[pb["index"]][0]
            due = pb["t0"] + t_ms / 1000.0 / speed
            if now >= due:
                values = points[pb["index"]][1]
                if pb["index"] + 1 < len(points):
                    next_t = points[pb["index"] + 1][0]
                    duration = int(max(40, min(9999, (next_t - t_ms) / speed)))
                else:
                    duration = 300
                self._send_group(
                    [f"#{axis:03d}P{pulse:04d}T{duration:04d}!"
                     for axis, pulse in enumerate(values)])
                self._start_base_motion(values[0], duration)
                pb["index"] += 1
                if pb["index"] >= len(points):
                    pb["finish"] = now + duration / 1000.0
        if pb["finish"] is not None and now >= pb["finish"]:
            self.playback = None
            with self.state.lock:
                self.state.playing = False
            self.state.add_log("示教复现完成")

    def _save_home(self) -> None:
        """把当前六轴实测位置保存为「回默认姿态」的目标。"""
        if self.device is None:
            self.state.add_log("未连接，无法保存默认姿态", "warn")
            return
        self._cancel_playback("保存默认姿态")
        pulses = self._read_all()
        now = time.monotonic()
        with self.state.lock:
            home = []
            for axis in range(6):
                value = pulses.get(axis)
                if value is None and axis == 0 and self.state.base_motion is not None:
                    value = round(self._base_estimate_locked(now))
                if value is None:
                    value = self.state.pulses[axis]
                home.append(int(max(500, min(2500, value))))
            self.state.settings["home_pose"] = home
            settings_copy = json.loads(json.dumps(self.state.settings))
        save_settings(settings_copy)
        self.state.add_log(
            "已把当前姿态保存为默认：" + " ".join(f"{pulse:04d}" for pulse in home))

    def _apply_settings(self, settings: dict) -> None:
        with self.state.lock:
            for axis, values in settings.get("axes", {}).items():
                if axis in self.state.settings["axes"]:
                    for key in ("sign", "zero", "ppd"):
                        if key in values:
                            value = values[key]
                            if key == "sign":
                                value = 1 if value >= 0 else -1
                            elif key == "zero":
                                value = int(max(500, min(2500, value)))
                            else:
                                value = float(max(0.5, min(50.0, value)))
                            self.state.settings["axes"][axis][key] = value
            jaw = settings.get("jaw", {})
            for key in ("open", "closed"):
                if key in jaw:
                    self.state.settings["jaw"][key] = int(max(500, min(2500, jaw[key])))
            if "max_deg" in jaw:
                self.state.settings["jaw"]["max_deg"] = float(max(5, min(80, jaw["max_deg"])))
            if "closed_loop" in settings:
                self.state.settings["closed_loop"] = bool(settings["closed_loop"])
            if "closed_loop_deadband" in settings:
                self.state.settings["closed_loop_deadband"] = int(
                    max(0, min(60, settings["closed_loop_deadband"])))
            if "closed_loop_max_attempts" in settings:
                self.state.settings["closed_loop_max_attempts"] = int(
                    max(0, min(5, settings["closed_loop_max_attempts"])))
            settings_copy = json.loads(json.dumps(self.state.settings))
        if not self.state.settings.get("closed_loop", True):
            self.corrections.clear()
        save_settings(settings_copy)
        self.state.add_log("已保存设置")


class Renderer(threading.Thread):
    """把最新脉宽映射成 CAD 关节角，离线渲染成 JPEG。"""

    VIEWS = {
        "iso": (140.0, -19.0, 0.58, (0.01, 0.13, 0.14)),
        "front": (180.0, -12.0, 0.64, (0.01, 0.14, 0.13)),
        "side": (90.0, -14.0, 0.64, (0.01, 0.14, 0.13)),
        "top": (140.0, -64.0, 0.78, (0.01, 0.12, 0.08)),
    }

    def __init__(self, state: SharedState):
        super().__init__(daemon=True, name="jibot-render")
        self.state = state
        self.frame = b""
        self.frame_id = 0
        self.cond = threading.Condition()
        self.display = np.array(DEFAULT_POSE, dtype=float)
        self.camera = mujoco.MjvCamera()
        self._set_view("iso")
        self.stop_event = threading.Event()
        self.model = self._load_model()
        self.data = mujoco.MjData(self.model)
        self.renderer = mujoco.Renderer(self.model, height=RENDER_H, width=RENDER_W)
        self.backdrop = self._make_backdrop()
        self.joint_addr = {
            f"axis{axis:03d}": int(self.model.joint(f"axis{axis:03d}").qposadr[0])
            for axis in range(6)
        }
        self.passive = {
            name: int(self.model.joint(name).qposadr[0])
            for name in ("jaw_right_passive", "jaw_left_passive",
                         "jaw_right_link", "jaw_left_link")
        }

    def _load_model(self) -> mujoco.MjModel:
        tree = ET.parse(MODEL_XML)
        tree.find("compiler").set("meshdir", (MODEL_XML.parent / "meshes").as_posix())
        visual = tree.find("visual")
        global_el = visual.find("global") if visual is not None else None
        if global_el is None:
            global_el = ET.SubElement(visual, "global") if visual is not None else None
        if global_el is not None:
            global_el.set("offwidth", str(RENDER_W))
            global_el.set("offheight", str(RENDER_H))
            global_el.set("azimuth", "140")
            global_el.set("elevation", "-19")
        headlight = visual.find("headlight") if visual is not None else None
        if headlight is not None:
            headlight.set("ambient", "0.42 0.43 0.47")
            headlight.set("diffuse", "0.62 0.64 0.70")
        quality = ET.SubElement(visual, "quality")
        quality.set("shadowsize", "4096")
        world = tree.find("worldbody")
        ET.SubElement(world, "light", pos="0.75 -0.55 0.9", dir="-0.65 0.45 -1",
                      diffuse="0.20 0.24 0.30", specular="0.08 0.08 0.08")
        ET.SubElement(world, "light", pos="0.05 0.10 1.05", dir="0 0 -1",
                      diffuse="0.30 0.32 0.36", cutoff="62", exponent="8")
        return mujoco.MjModel.from_xml_string(
            ET.tostring(tree.getroot(), encoding="unicode"))

    def _make_backdrop(self) -> np.ndarray:
        """深色渐变 + 青色辉光，用 screen 混合垫在渲染图下面。"""
        height, width = RENDER_H, RENDER_W
        yy = np.linspace(0, 1, height, dtype=np.float32)[:, None]
        xx = np.linspace(0, 1, width, dtype=np.float32)[None, :]
        bg = np.zeros((height, width, 3), np.float32)
        bg[:] = np.array([0.030, 0.043, 0.058], np.float32)
        bg += (1 - yy)[..., None] * np.array([0.012, 0.020, 0.030], np.float32)
        glow = ((xx - 0.40) ** 2) + ((yy - 0.62) ** 2) * 0.9
        bg += np.exp(-glow / 0.10)[..., None] * np.array([0.022, 0.080, 0.075], np.float32)
        blue = ((xx - 0.90) ** 2) + ((yy - 0.08) ** 2)
        bg += np.exp(-blue / 0.16)[..., None] * np.array([0.020, 0.035, 0.070], np.float32)
        return np.clip(bg, 0, 1) * 255.0

    def _set_view(self, name: str) -> None:
        azimuth, elevation, distance, lookat = self.VIEWS.get(name, self.VIEWS["iso"])
        self.camera.azimuth = azimuth
        self.camera.elevation = elevation
        self.camera.distance = distance
        self.camera.lookat[:] = lookat

    def view(self, name: str) -> None:
        self._set_view(name)

    def shutdown(self) -> None:
        self.stop_event.set()

    def run(self) -> None:
        last = time.monotonic()
        fps_clock = last
        frames = 0
        while not self.stop_event.is_set():
            now = time.monotonic()
            dt = max(1e-3, now - last)
            last = now
            with self.state.lock:
                base_motion = self.state.base_motion
                # 底座手动拖动时把外推帽放长，填满 120 ms 的回读空档；
                # 静止时帽短一些，避免噪声被放大。
                base_cap = 0.20 if now < self.state.base_moving_until else 0.08
                values = []
                for axis in range(6):
                    if axis == 0 and base_motion is not None:
                        # 底座指令运动：按 start→target/T 的包络直接驱动仿真，
                        # 不等待 $BUS（运动期间它只回 @BUS_BUSY!）。
                        span = max(1e-3, base_motion["end"] - base_motion["begin"])
                        u = min(1.0, max(0.0, (now - base_motion["begin"]) / span))
                        values.append(base_motion["start"]
                                      + (base_motion["target"] - base_motion["start"]) * u)
                        continue
                    # 其余轴按采样时刻和速度外推到“现在”。
                    cap = base_cap if axis == 0 else 0.12
                    age = min(cap, max(0.0, now - self.state.pulse_time[axis]))
                    values.append(self.state.pulses[axis] + self.state.pulse_slope[axis] * age)
                targets = np.clip(np.array(values, dtype=float), 500.0, 2500.0)
                settings = json.loads(json.dumps(self.state.settings))
                teaching = self.state.teaching
            # 指数平滑，只补一帧左右的回读间隔；tau 越小越跟手、越大越顺。
            tau = 0.015 if teaching else 0.02
            alpha = 1.0 - math.exp(-dt / tau)
            self.display += (targets - self.display) * alpha
            image = self._render(settings)
            with self.cond:
                self.frame = image
                self.frame_id += 1
                self.cond.notify_all()
            frames += 1
            if now - fps_clock >= 1.0:
                with self.state.lock:
                    self.state.fps = frames / (now - fps_clock)
                frames = 0
                fps_clock = now
            elapsed = time.monotonic() - now
            time.sleep(max(0.0, 1 / 30 - elapsed))

    def _render(self, settings: dict) -> bytes:
        pulses = self.display
        data = self.data
        for axis in range(5):
            values = settings["axes"][f"{axis:03d}"]
            deg = values["sign"] * (pulses[axis] - values["zero"]) / max(0.01, values["ppd"])
            data.qpos[self.joint_addr[f"axis{axis:03d}"]] = math.radians(deg)
        jaw = settings["jaw"]
        span = jaw["closed"] - jaw["open"]
        opening = 0.0 if abs(span) < 1e-6 else max(
            0.0, min(1.0, (jaw["closed"] - pulses[5]) / span))
        data.qpos[self.joint_addr["axis005"]] = 0.0
        data.qpos[self.passive["jaw_right_passive"]] = math.radians(jaw["max_deg"] * opening)
        data.qpos[self.passive["jaw_left_passive"]] = math.radians(-jaw["max_deg"] * opening)
        data.qpos[self.passive["jaw_right_link"]] = math.radians(-0.7 * jaw["max_deg"] * opening)
        data.qpos[self.passive["jaw_left_link"]] = math.radians(0.7 * jaw["max_deg"] * opening)
        mujoco.mj_kinematics(self.model, data)
        mujoco.mj_forward(self.model, data)
        self.renderer.update_scene(data, camera=self.camera)
        pixels = self.renderer.render().astype(np.float32)
        if pixels.shape == self.backdrop.shape:
            # screen 混合：纯黑背景变成渐变，机械臂保持金属质感
            pixels = 255.0 - (255.0 - pixels) * (255.0 - self.backdrop) / 255.0
        buffer = io.BytesIO()
        Image.fromarray(np.clip(pixels, 0, 255).astype(np.uint8)).save(
            buffer, format="JPEG", quality=JPEG_QUALITY)
        return buffer.getvalue()

    def latest(self, after_id: int, timeout: float = 1.0):
        with self.cond:
            if self.frame_id == after_id:
                self.cond.wait(timeout)
            return self.frame_id, self.frame


class Handler(BaseHTTPRequestHandler):
    server_version = "JibotTwin/1.0"
    disable_nagle_algorithm = True   # MJPEG 帧边界不等待 ACK，降低画面延迟
    state: SharedState = None      # type: ignore[assignment]
    bridge: Bridge = None          # type: ignore[assignment]
    renderer: Renderer = None      # type: ignore[assignment]

    def log_message(self, format, *args):  # noqa: A002 - 标准签名
        pass

    # --- 静态文件 ---------------------------------------------------------
    def do_GET(self) -> None:  # noqa: N802
        path = self.path.split("?", 1)[0]
        if path == "/stream":
            self._stream()
            return
        if path == "/api/state":
            self._json(self.state.snapshot())
            return
        if path == "/api/ports":
            ports = [{"device": p.device, "description": p.description or ""}
                     for p in sorted(list_ports.comports(), key=lambda p: p.device)]
            self._json({"ports": ports, "preferred": self.state.settings.get("port", "")})
            return
        self._static(path)

    def _static(self, path: str) -> None:
        name = "index.html" if path in ("", "/") else path.lstrip("/")
        target = (UI_DIR / name).resolve()
        if UI_DIR.resolve() not in target.parents and target != UI_DIR.resolve():
            self.send_error(403)
            return
        if not target.is_file():
            self.send_error(404)
            return
        content_type = {
            ".html": "text/html; charset=utf-8",
            ".css": "text/css; charset=utf-8",
            ".js": "application/javascript; charset=utf-8",
            ".svg": "image/svg+xml",
            ".png": "image/png",
        }.get(target.suffix, "application/octet-stream")
        data = target.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    # --- MJPEG ------------------------------------------------------------
    def _stream(self) -> None:
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        frame_id = 0
        try:
            while True:
                frame_id, frame = self.renderer.latest(frame_id, timeout=2.0)
                if not frame:
                    continue
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                 + str(len(frame)).encode("ascii") + b"\r\n\r\n")
                self.wfile.write(frame)
                self.wfile.write(b"\r\n")
        except (BrokenPipeError, ConnectionResetError, OSError):
            return

    # --- API --------------------------------------------------------------
    def do_POST(self) -> None:  # noqa: N802
        path = self.path.split("?", 1)[0]
        length = int(self.headers.get("Content-Length") or 0)
        try:
            body = json.loads(self.rfile.read(length).decode("utf-8")) if length else {}
        except ValueError:
            self._json({"ok": False, "error": "JSON 格式错误"}, status=400)
            return
        try:
            if path == "/api/connect":
                port = str(body.get("port", "")).strip()
                self.bridge.submit("connect", port=port)
                self._json({"ok": True})
            elif path == "/api/disconnect":
                self.bridge.submit("disconnect")
                self._json({"ok": True})
            elif path == "/api/move":
                axis = int(body["axis"])
                if not 0 <= axis <= 5:
                    raise ValueError("轴号须为 0–5")
                self.bridge.submit("move", axis=axis, pulse=int(body["pulse"]),
                                   duration=int(body.get("duration", 600)))
                self._json({"ok": True})
            elif path == "/api/step":
                axis = int(body["axis"])
                degrees = float(body["degrees"])
                if not 0 <= axis <= 5:
                    raise ValueError("轴号须为 0–5")
                with self.state.lock:
                    current = self.state.pulses[axis]
                    values = self.state.settings["axes"][f"{axis:03d}"]
                pulse = int(round(current + values["sign"] * values["ppd"] * degrees))
                self.bridge.submit("move", axis=axis, pulse=pulse, duration=600)
                self._json({"ok": True, "pulse": pulse})
            elif path == "/api/stop":
                self.bridge.submit("stop")
                self._json({"ok": True})
            elif path == "/api/teach":
                self.bridge.submit("teach", enabled=bool(body.get("enabled")))
                self._json({"ok": True})
            elif path == "/api/teach/replay":
                speed = float(body.get("speed", 1.0))
                self.bridge.submit("replay", speed=speed)
                self._json({"ok": True})
            elif path == "/api/teach/replay/stop":
                self.bridge.submit("replay_stop")
                self._json({"ok": True})
            elif path == "/api/home":
                self.bridge.submit("home")
                self._json({"ok": True})
            elif path == "/api/home/save":
                self.bridge.submit("save_home")
                self._json({"ok": True})
            elif path == "/api/settings":
                settings = body.get("settings")
                if not isinstance(settings, dict):
                    raise ValueError("settings 须为对象")
                self.bridge.submit("settings", settings=settings)
                self._json({"ok": True})
            elif path == "/api/view":
                self.renderer.view(str(body.get("view", "iso")))
                self._json({"ok": True})
            else:
                self._json({"ok": False, "error": "未知接口"}, status=404)
        except (KeyError, TypeError, ValueError) as error:
            self._json({"ok": False, "error": str(error)}, status=400)

    def _json(self, payload: dict, status: int = 200) -> None:
        data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)


def main() -> int:
    parser = argparse.ArgumentParser(description="Jibot1 MuJoCo 数字孪生上位机")
    parser.add_argument("--port", type=int, default=HTTP_PORT, help="本地网页端口")
    parser.add_argument("--serial", default="", help="启动后自动连接的串口，如 COM13")
    parser.add_argument("--no-browser", action="store_true", help="不自动打开浏览器")
    args = parser.parse_args()

    settings = load_settings()
    state = SharedState(settings)
    bridge = Bridge(state)
    renderer = Renderer(state)
    Handler.state = state
    Handler.bridge = bridge
    Handler.renderer = renderer

    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    server.daemon_threads = True
    # MuJoCo 的 OpenGL 上下文必须在创建它的线程里使用；主线程负责渲染，
    # HTTP 服务和串口各跑一个后台线程。
    threading.Thread(target=server.serve_forever, daemon=True, name="jibot-http").start()
    bridge.start()
    state.add_log("数字孪生服务已启动")
    if args.serial:
        bridge.submit("connect", port=args.serial)
    elif settings.get("port"):
        state.add_log(f"自动连接上次的串口 {settings['port']}")
        bridge.submit("connect", port=settings["port"])
    else:
        state.add_log("选择串口后点击「连接」")

    url = f"http://127.0.0.1:{args.port}/"
    print(f"Jibot1 数字孪生上位机: {url}")
    print("按 Ctrl+C 退出")
    if not args.no_browser:
        threading.Timer(0.8, lambda: webbrowser.open(url)).start()
    try:
        renderer.run()
    except KeyboardInterrupt:
        pass
    finally:
        renderer.shutdown()
        bridge.shutdown()
        # 等串口线程退出：如果正在示教，_close 会先按当前位置重新上锁。
        bridge.join(3.0)
        server.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
