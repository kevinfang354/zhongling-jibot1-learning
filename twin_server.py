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
import sys
import threading
import time
import webbrowser
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import numpy as np
from jaw_kinematics import JawKinematics
import teach_motion
import board_flow
import native_replay
import smooth_motion
import axis_calib
from jibot import config, playback, protocol
from jibot.config import DEFAULT_POSE, SETTINGS_FILE, default_settings
from jibot.protocol import AXIS_NAMES, AXIS_TOLERANCE, BASE_RE, BUS_HEX_RE, PRAD_RE

BASE = Path(__file__).resolve().parent
sys.path.insert(0, str(BASE))
import jibot_lab  # noqa: E402,F401  (把原项目加入 sys.path)

import xml.etree.ElementTree as ET  # noqa: E402

import mujoco  # noqa: E402
import serial  # noqa: E402
from PIL import Image  # noqa: E402
from serial.tools import list_ports  # noqa: E402

from live_scene import MODEL_XML  # noqa: E402
from twin_vision import POSE_TOLERANCE, VisionStation  # noqa: E402
from endpoint_check import EndpointCheck
import hold_guard
from validate_model import firmware_tip  # noqa: E402
import vlm_agent  # noqa: E402
import twin_report  # noqa: E402

def axis_tolerance(axis):
    return AXIS_TOLERANCE.get(axis, POSE_TOLERANCE)


def axis_settle(axis):
    return 0.45 if axis == 3 else 0.40 if axis == 0 else 0.20
import deepseek_advice  # noqa: E402

UI_DIR = BASE / "twin_ui"
RENDER_W, RENDER_H = 1100, 700
JPEG_QUALITY = 82
HTTP_PORT = 8765
RECORD_INTERVAL_MS = 100
RECORDING_FILE = BASE / "teach_recording.json"

# 总线舵机单轴回读实测约 7 ms；底座 000 只能走 $BUS 诊断，回包约 120 ms。
PRAD_TIMEOUT = 0.12
BUS_TIMEOUT = 0.40
BASE_EVERY_IDLE = 9     # 底座不动时，每 9 圈读一次，把带宽让给 001–005
BASE_EVERY_MOVING = 2   # 底座一动就每 2 圈读一次
BASE_EVERY_START = 6

def load_settings() -> dict:
    return config.load_settings(SETTINGS_FILE)


def save_settings(settings: dict) -> None:
    config.save_settings(settings, SETTINGS_FILE)


class SharedState:
    """线程之间共享的状态（串口线程写，HTTP/渲染线程读）。"""

    def __init__(self, settings: dict):
        self.lock = threading.Lock()
        self.settings = settings
        self.board_target = None
        self.ip_version = 0
        self.run_end = None
        self.last_endpoint = None
        self.checked_end = None
        self.native_active = False
        self.stream_active = False
        self.native_trace = deque(maxlen=6000)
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
        self.hold_info = None
        self.low_warning = ""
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
                if self.board_target is not None:
                    pulse = self.board_target[axis]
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
                    "angle": round(angle, 1), "ok": self.ok[axis] and self.board_target is None, "opening": opening,
                })
            return {
                "board_target": self.board_target is not None,
                "native_profile": True, "native_active": self.native_active,
                "smooth_profile": True, "stream_profile": True,
                "stream_active": self.stream_active, "stream_tiers": list(smooth_motion.TIERS),
                "ip_version": self.ip_version if self.connected else 0,
                "endpoint": self.last_endpoint,
                "run_left": max(0., self.run_end-time.monotonic()) if self.run_end else None,
                "connected": self.connected, "teaching": self.teaching,
                "hold_info": self.hold_info, "low_warning": self.low_warning,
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

    def __init__(self, state: SharedState, vision=None, *, tap=None):
        self.tap = tap
        super().__init__(daemon=True, name="jibot-serial")
        self.state = state
        self.vision = vision
        self.vision_grid_record = None
        self.vision_job = None
        self.vision_record_invalid = False
        self.vision_home_watch = None
        self.device: serial.Serial | None = None
        self.commands: deque = deque()
        self.command_lock = threading.Lock()
        self.stop_event = threading.Event()
        self.fast_axis = None
        self.fast_until = 0.0
        self.priority_axis = 1      # 正在动的轴排到每圈最前面读
        self.ip_version = 0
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
        self.record_bad = False
        self.record_last_ms = -RECORD_INTERVAL_MS
        self.playback: dict | None = None
        self.hold = None
        self.last_recording = self._load_recording()
        self.state.low_warning = hold_guard.warning(p for _,p in self.last_recording)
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
            if kind != "settings":
                with self.state.lock:
                    self.state.checked_end = None
            if (self.playback and (self.playback.get("firmware") or self.playback.get("native")
                                   or self.playback.get("stream"))
                    and kind not in ("stop", "disconnect", "replay_stop")):
                self.state.add_log("平滑连续复现中，请先停止复现" if self.playback.get("stream") else "板上插补中，请先停止复现", "warn")
                continue
            if self.vision_job is not None and kind not in ("stop", "disconnect"):
                self.state.add_log("视觉取物正在运行，请先停止任务。", "warn")
                continue
            if self.vision_grid_record is not None and kind not in ("stop", "disconnect", "teach"):
                self.state.add_log("棋盘示教中，请先锁定姿态。", "warn")
                continue
            if self.vision is not None and kind in (
                    "connect", "disconnect", "move", "home", "stop", "teach", "vision_teach",
                    "vision_home", "replay"):
                self.vision.clear_hover()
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
            elif kind == "vision_teach":
                try:
                    self._teach_grid(kw["cell"])
                except (RuntimeError, ValueError) as error:
                    self.vision.set_task(str(error))
                    self.state.add_log(str(error), "warn")
            elif kind in ("sparse_anchor", "route_hover", "route_pick", "route_release", "vision_home"):
                try:
                    if kind == "sparse_anchor":
                        self._record_sparse_anchor(kw["cell"])
                    elif kind == "vision_home":
                        self._start_vision_home()
                    elif kind == "route_hover":
                        self._start_route_hover(kw["cell"])
                    elif kind == "route_pick":
                        self._start_route_pick(kw["cell"])
                    else:
                        self._start_route_release()
                except (RuntimeError, ValueError) as error:
                    if kind == "sparse_anchor":
                        self.vision.set_anchor_result(kw["cell"], "error", str(error))
                    self.vision.set_task(str(error))
                    self.state.add_log(str(error), "warn")
            elif kind == "replay":
                self._start_playback(float(kw.get("speed", 1.0)), kw.get("firmware", False), kw.get("smooth", False), kw.get("native", False), kw.get("trial"), kw.get("stream", False), kw.get("tier"))
            elif kind == "replay_stop":
                self._cancel_playback("用户停止")
            elif kind == "settings":
                self._apply_settings(kw["settings"])

    # --- 串口 -------------------------------------------------------------
    def _connect(self, port: str, quiet: bool = False) -> None:
        self._close()
        self.ip_version = 0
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
        self._write(b"$GETA!")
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
            changed_port = self.state.settings.get("port") != port
            self.state.settings["port"] = port
            self.state.error = ""
        if changed_port:
            save_settings(self.state.settings)
        self.want_connected = True
        self.port_hint = port
        self.reconnect_at = 0.0
        self.state.add_log(
            (f"已自动重连 {port}，握手 AAA" if quiet else f"已连接 {port}，握手 AAA"))
        # 重连需要恢复扭力时，先按旧逻辑锁定，避免版本探测延缓锁定。
        if not self.reconnect_lock:
            self._probe_ip()
        for axis in range(1, 6):
            self._read_axis(axis)
        position = self._read_base()
        self.fast_axis = None
        if self.reconnect_lock:
            self.reconnect_lock = False
            self._lock_pose("掉线重连后恢复扭力")
            self._probe_ip()
        elif all(self.state.ok[i] and 500<=self.state.pulses[i]<=2500 for i in hold_guard.PITCH):
            self._watch(dict(self.state.pulses),"相对连接时",.35)
        if self.ip_version:
            self.state.add_log(f"已识别 IP{self.ip_version} 板上插补固件")
        else:
            self.state.add_log("未检测到 IP1 或 IP2，普通电脑回放仍可用")
        if position is not None:
            self.state.add_log(f"000 {self.base_source} P={position}，耗时 {self.base_elapsed_ms:.1f} ms")
        else:
            self.state.add_log("000 未得到有效位置，请在空闲时重试回读", "warn")

    def _probe_ip(self):
        reply = self._query(protocol.IPV, .20, False)
        self.ip_version = protocol.ip_version(reply)
        with self.state.lock:
            self.state.ip_version = self.ip_version
        return self.ip_version

    def _close(self) -> None:
        if self.vision is not None:
            self.vision.clear_hover()
            if self.vision.anchor_result is not None and self.vision.anchor_result["result"] == "pending":
                self.vision.set_anchor_result(self.vision.anchor_result["cell"], "error", "串口断开，本次未保存。")
        if self.vision_job is not None:
            self._end_vision_pick("串口断开，视觉任务已取消", stop=True)
        if self.vision_grid_record is not None:
            self.vision_record_invalid = True
        self.vision_home_watch = None
        self.corrections.clear()
        self._cancel_playback("断开串口")
        if self.device is not None and self.state.teaching:
            try:
                self._lock_pose("断开前恢复扭力")
            except Exception:  # noqa: BLE001 - 关闭时不能再抛出
                pass
        if self.vision_grid_record is not None:
            self.vision_grid_record = None
            self.vision.route_record = False
            self.vision.set_task("示教中断，本次路径未保存。")
        if self.vision is not None and self.vision.busy:
            self.vision.set_task("串口连接已结束，未完成的视觉操作已取消。")
        if self.device is not None:
            try:
                self.device.close()
            except Exception:  # noqa: BLE001
                pass
            self.device = None
        self._watch()
        with self.state.lock:
            self.state.connected = False
            self.state.teaching = False
            self.state.handshake = ""
            self.state.ip_version = 0
            self.state.last_endpoint = None
            self.state.checked_end = None

    def _fail(self, message: str, quiet: bool = False) -> None:
        if self.tap is not None:
            self.tap.fail("串口", message)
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

    def _write(self, frame):
        n = self.device.write(frame)
        if self.tap is not None:
            self.tap.sent(frame, n)

    def _observe_read(self, axis, pulse, buf):
        if self.tap is not None:
            self.tap.read(axis, pulse, endpoint=(self.playback or {}).get("phase") == "finish",
                          reason="回包无效" if buf else "回读超时")

    def _send(self, frame: bytes) -> None:
        if self.device is not None:
            self._write(frame)

    def _send_group(self, frames: list[str]) -> None:
        """把多条 # 指令包进 {} 一次发出，避免固件 uart1_get_ok 忙时丢帧。"""
        if self.device is None or not frames:
            return
        self._write(protocol.group(frames))

    def _send_pose_group(self, values, duration: int) -> None:
        """Send 000 alone, then 001-005 as one group after a short frame gap.

        The old bus servo on 000 ignores position frames inside ``{...}``, and
        the HAL firmware also needs a gap between frames; sending the group and
        the base back-to-back loses one of them.
        """
        values = {int(axis): int(pulse) for axis, pulse in values.items()}
        if 0 in values:
            with self.state.lock:
                current = self.state.pulses[0]
            # A slow 1500 ms ramp for a 30 P move leaves the old 000 servo
            # inside its dead zone.  Scale its time to the distance.
            base_duration = max(300, min(int(duration), 6 * abs(values[0] - current)))
            self._send(protocol.position(0, values[0], base_duration).encode("ascii"))
            time.sleep(0.03)
            values = {axis: pulse for axis, pulse in values.items() if axis}
        if not values:
            return
        frames = [protocol.position(axis, pulse, duration) for axis, pulse in values.items()]
        if len(frames) == 1:
            self._send(frames[0].encode("ascii"))
        else:
            self._send_group(frames)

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
        self._write(frame)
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

    def _read_axis(self, axis: int, timeout=PRAD_TIMEOUT) -> int | None:
        buf = self._query(protocol.prad(axis), timeout)
        pulse = protocol.read_value(axis, buf)
        self._observe_read(axis, pulse, buf)
        with self.state.lock:
            self.state.ok[axis] = pulse is not None
        if pulse is not None:
            self._store_pulse(axis, pulse)
        return pulse

    _base_value = staticmethod(protocol.base_value)

    def _read_base(self) -> int | None:
        started = time.monotonic()
        pulse = None
        self.base_source = "快速回读"
        if self.ip_version == 2:
            buf = self._query(b"#000PRAD!", PRAD_TIMEOUT, report_latency=False)
            pulse = self._base_value(buf)
            self._observe_read(0, pulse, buf)
        if pulse is None:
            self.base_source = "诊断回读"
            buf = self._query(b"$BUS:000!", BUS_TIMEOUT, report_latency=False)
            match = BUS_HEX_RE.search(buf)
            if match and len(match.group(1)) % 2 == 0:
                pulse = self._base_value(bytes.fromhex(match.group(1).decode("ascii")))
            self._observe_read(0, pulse, buf)
        self.base_elapsed_ms = (time.monotonic() - started) * 1000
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
        if self.playback is not None:
            self._service_playback()
            return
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
        # 记录主体关节采样时刻，避免较慢的诊断回读推迟本帧时间戳。
        arm_sample_at = time.monotonic()
        with self.state.lock:
            fast_teach = self.ip_version == 2 and self.state.teaching
        self.base_counter += 1
        if fast_teach or self.base_counter >= self.base_every:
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
        self._service_vision_home_watch()
        self._record_sample(arm_sample_at)
        self._service_hold()
        if self.vision_job is not None:
            self._service_vision_pick()
        self.poll_count += 1
        now = time.monotonic()
        elapsed = now - self.poll_clock
        if elapsed >= 1.0:
            with self.state.lock:
                self.state.poll_hz = self.poll_count / elapsed
            self.poll_count = 0
            self.poll_clock = now

    def _watch(self, ref=None, label="", wait=0):
        self.hold = None
        if ref is not None:
            self.hold = dict(ref=ref, label=label, at=time.monotonic()+wait, rows=[], alarm=None)
        with self.state.lock:
            self.state.hold_info = None if ref is None else {"text": label+" · 等待停稳回读"}

    def _service_hold(self):
        h = self.hold
        now = time.monotonic()
        if not h or now < h["at"] or self.corrections or self.vision_job or self.state.teaching:
            return
        with self.state.lock:
            fresh = all(self.state.ok[i] and h["at"] <= self.state.pulse_time[i] <= now
                        and now-self.state.pulse_time[i] < .4 and 500<=self.state.pulses[i]<=2500
                        for i in hold_guard.PITCH)
            row = dict(self.state.pulses)
        rows = h["rows"]
        if not fresh:
            if now-h["at"] < .4:
                return
            rows.clear()
            out = {"reason":"回读缺失", "text":"无法判断是否保持"}
        else:
            rows.append(row)
            del rows[:-5]
            out = hold_guard.metrics(h["ref"], rows)
            if len(rows)<3 and not out["reason"]:
                out["reason"] = "采样中"
        h["at"] = now+.10
        reason = out["reason"]
        out["text"] = h["label"]+" · "+(reason or "回读平稳")+" · "+out["text"]
        with self.state.lock:
            self.state.hold_info = out
        if reason and reason != "采样中" and h["label"]=="悬停":
            self.vision.clear_hover_mark()
        if reason != "采样中" and h["alarm"] != reason:
            if h["alarm"] is None or now-h.get("logged",0)>2:
                self.state.add_log(out["text"], "warn" if reason else "info")
                h["alarm"], h["logged"] = reason, now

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
        skip = {int(axis) for axis in self.state.settings.get("closed_loop_skip", [3])
                if isinstance(axis, (int, float))}
        for axis in list(self.corrections):
            if (axis == 3 and not self.calibration) or (axis != 3 and axis in skip):
                del self.corrections[axis]
                continue
            item = self.corrections[axis]
            if now < item["due"]:
                continue
            with self.state.lock:
                actual = self.state.pulses[axis]
                last = self.state.pulse_time[axis]
            if axis == 3:
                item.setdefault("samples", [])
                item.setdefault("sample_time", -1.)
            if item.get("home") or axis == 3:
                if now > item["due"]+1.25:
                    del self.corrections[axis]
                    self.state.add_log(f"{axis:03d} 复位未获稳定反馈，停止校正", "warn")
                    continue
                if last < item["due"] or last <= item["sample_time"]:
                    if axis != 0:
                        continue
                    actual = self._read_base()
                    if actual is None:
                        continue
                    last = self.state.pulse_time[axis]
                if not self.state.ok[axis] or actual is None or not 500 <= actual <= 2500:
                    continue
                item["sample_time"] = last
                item["samples"].append(actual)
                window = item["samples"][-3:]
                if len(window)<3 or max(window)-min(window)>3:
                    continue
                actual = sorted(window)[1]
            elif now - last > 0.25:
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
            if item.get("home") and axis in (1,2):
                previous = item.get("previous_error")
                if abs(error)>18 or (previous is not None and
                                      (previous*error<=0 or abs(error)>abs(previous)-2)):
                    self.state.add_log(f"{axis:03d} 复位残差 {error:+d} P，偏差过大、换向或无明显改善，停止追加", "warn")
                    del self.corrections[axis]
                    continue
                # Only integrate after measured improvement. Bound TOTAL offset.
                compensation = max(-16, min(16, item.get("offset",0)+error))
                if compensation == item.get("offset",0):
                    del self.corrections[axis]
                    continue
                item.update(previous_error=error,offset=compensation)
            corrected = max(500, min(2500, target + compensation))
            if axis == 3:
                corrected = axis_calib.inverse(self.calibration, axis, target, actual)
                if (item["attempts"] or corrected is None or abs(corrected-target) > 8
                        or abs(error) > 18 or (corrected-actual)*error <= 0):
                    self.state.add_log("003 回差模型超出适用范围或已校正一次，停止追加", "warn")
                    del self.corrections[axis]
                    continue
            duration = max(180, min(600, abs(error) * 12))
            if not self._safe_target({axis: corrected}):
                self.corrections.clear()
                return
            self.device.reset_input_buffer()
            self._write(protocol.position(axis, corrected, duration).encode("ascii"))
            if axis == 0:
                self._start_base_motion(corrected, duration)
            item["attempts"] += 1
            if item.get("home") or axis == 3:
                item["samples"].clear()
            item["due"] = time.monotonic() + duration / 1000.0 + (0.40 if axis == 0 else 0.20)
            self.state.add_log(
                f"{axis:03d} 闭环校正：目标 {target}，实测 {actual}，"
                f"补偿到 {corrected}（{duration} ms）")
            self.fast_axis = axis
            self.fast_until = now + 2.0
            # Each ordinary home correction gets its own polling cycle.
            if item.get("home"):
                break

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

    def _safe_target(self, updates):
        try:
            current = {j: self._read_axis(j) for j in hold_guard.PITCH}
            hold_guard.require([current, {**current, **updates}])
            return True
        except ValueError as error:
            self.state.add_log(str(error), "warn")
            return False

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
        self._watch()
        pulse = max(500, min(2500, int(pulse)))
        duration = max(20, min(9999, int(duration)))
        if not self._safe_target({axis: pulse}):
            return
        frame = protocol.position(axis, pulse, duration).encode("ascii")
        self.device.reset_input_buffer()
        self._write(frame)
        # 不预写目标值：画面只显示实测位置，避免“先跳到目标再跳回来”。
        if axis == 0:
            self._start_base_motion(pulse, duration)
        self.fast_axis = axis
        self.fast_until = time.monotonic() + 2.5
        if self.state.settings.get("closed_loop", True):
            settle = axis_settle(axis)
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
        if not self._safe_target(dict(enumerate(home))):
            return
        self._send_pose_group(dict(enumerate(home)), 2500)
        self._start_base_motion(home[0], 2500)
        self._watch(home,"复位",3.2)
        self.fast_axis = None
        self.fast_until = 0.0
        if self.state.settings.get("closed_loop", True):
            now = time.monotonic()
            for axis in range(6):
                self.corrections[axis] = {
                    "target": home[axis],
                    "due": now + 2.5 + axis_settle(axis),
                    "home": True, "samples": [], "sample_time": -1.0,
                    "attempts": 0,
                }
        self.state.add_log(
            "回到默认姿态（2500 ms）：" + " ".join(str(pulse) for pulse in home))

    def _stop(self) -> None:
        self._watch()
        if self.vision_job is not None:
            self._end_vision_pick("已急停，视觉任务取消")
        if self.vision_grid_record is not None:
            self.vision_record_invalid = True
        if self.vision_home_watch is not None:
            self.vision_home_watch = None
            self.vision.set_task("复位已急停，未完成。")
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

    def _record_sample(self, arm_sample_at=None) -> None:
        with self.state.lock:
            if not self.state.record_active:
                return
        now = time.monotonic()
        captured = now if arm_sample_at is None or self.vision_grid_record is not None else arm_sample_at
        t_ms = int((captured - self.record_t0) * 1000)
        if t_ms - self.record_last_ms < RECORD_INTERVAL_MS:
            return
        with self.state.lock:
            if self.vision_grid_record is not None:
                if t_ms > 60000:
                    self.vision_record_invalid = True
                    return
                if any(not self.state.ok[axis] or now - self.state.pulse_time[axis] > 0.70
                       for axis in range(5)):
                    return
            elif any(not self.state.ok[i] or not 500 <= self.state.pulses[i] <= 2500
                     or now - self.state.pulse_time[i] > (.75 if i == 0 else .35)
                     for i in range(6)):
                return
            values = [self.state.pulses[axis] for axis in range(6)]
            self.state.record_count = len(self.record_points) + 1
            self.state.record_seconds = t_ms / 1000.0
        self.record_points.append([t_ms, values])
        self.record_last_ms = t_ms
        if self.vision_grid_record is not None:
            with self.vision.lock:
                self.vision.last_sample=(t_ms,now)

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
        if self.vision_grid_record is not None:
            key, epoch = self.vision_grid_record
            self.vision_grid_record = None
            try:
                with self.vision.lock:
                    if self.vision_record_invalid or epoch != self.vision.board_epoch:
                        raise ValueError("示教已取消、超时、缺少回读或棋盘/相机已变化。")
                    mark = self.vision.mark_ms
                    selected = [pt for pt in self.record_points if mark is None or pt[0]<=mark]
                    self.vision.save(key, selected)
                message = (f"{key.split('/')[-1]}  的路线已保存，共 {len(selected)} 点，夹取帧 {selected[-1][0]/1000:.2f} 秒。"
                           "抓取时会先自动回到这条路线起点，不用手动移回。")
            except (OSError, ValueError) as error:
                message = f"路径未保存。{error}"
            self.vision.route_record = False
            self.vision.set_task(message)
            self.state.add_log(message)
            self.record_points = []
            self.record_last_ms = -RECORD_INTERVAL_MS
            return
        duration = self.record_points[-1][0] / 1000.0 if self.record_points else 0.0
        if self.record_bad or any(b[0] - a[0] > 900 for a,b in zip(self.record_points, self.record_points[1:])):
            self.state.add_log("本次卸力回显、位置回读不完整或采样中断，保留上次示教。", "warn")
        elif len(self.record_points) >= 2 and duration >= 0.3:
            self.last_recording = [list(point) for point in self.record_points]
            self.state.low_warning = hold_guard.warning(p for _,p in self.last_recording)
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
            self._watch()
            self.corrections.clear()
            with self.state.lock:
                self.state.base_motion = None
            initial = self._read_all()
            if self.vision_grid_record is None and any(
                    initial.get(i) is None or not 500 <= initial[i] <= 2500 for i in range(6)):
                self.state.add_log("起点六轴回读不完整，未卸力，请检查连接后重试。", "warn")
                return
            self.record_bad = False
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
                    self._write(frame.encode("ascii"))
                    buf = self._read_until(lambda data: b"!" in data, 0.08)
                    if b"PULK!" in buf:
                        delivered += 1
                        break
                    time.sleep(0.02)
            time.sleep(0.08)
            if self.device is not None:
                self.device.reset_input_buffer()
            self._start_recording()
            self.record_bad = delivered < 6
            if self.vision_grid_record is not None and delivered < 6:
                self.vision_record_invalid = True
                self._lock_pose("卸力回显不完整，已恢复保持")
                return
            self.state.add_log(
                f"示教模式：卸力指令回显 {delivered}/6，正在录制，请用手缓慢拖动机械臂",
                "warn" if delivered < 6 else "info")
        else:
            if not self.state.teaching:
                return
            self._lock_pose("已锁定当前姿态")

    def _lock_pose(self, message: str) -> None:
        """按回读位置重新上锁，位置命令不代表实际保持力。"""
        with self.state.lock:
            current = {axis: self.state.pulses[axis] for axis in range(6)}
            self.state.base_motion = None
        pulses = self._read_all()
        if self.vision_grid_record is not None and any(pulses.get(i) is None for i in range(5)):
            self.vision_record_invalid = True
        locks = {}
        for axis in range(6):
            value = pulses.get(axis)
            pulse = int(value if value is not None else current[axis])
            locks[axis] = pulse
            with self.state.lock:
                self.state.pulses[axis] = pulse
        if self.vision_grid_record is None and any(
                pulses.get(i) is None or not 500 <= pulses[i] <= 2500 for i in range(6)):
            self.record_bad = True
        # 锁定前的实测姿态作为示教记录的最后一帧。
        self._finish_recording(
            [int(pulses.get(axis) if pulses.get(axis) is not None else current[axis])
             for axis in range(6)])
        self._send_pose_group(locks, 400)
        if all(pulses.get(i) is not None and 500<=pulses[i]<=2500 for i in hold_guard.PITCH):
            self._watch(locks,"锁定",.55)
        else:
            self.state.add_log("锁定基准不完整，无法监测下偏", "warn")
        with self.state.lock:
            # 全部位置帧发完后才撤掉示教标志；中途失败时 _close 会再试一次。
            self.state.teaching = False
        self.fast_until = time.monotonic() + 1.0
        self.state.add_log(message + "（按实测位置上锁，400 ms）", "warn")

    # --- 复现 -------------------------------------------------------------
    def _check_vision_idle(self):
        if (self.device is None or self.state.teaching or self.playback is not None
                or self.vision_job is not None or self.corrections
                or time.monotonic() < self.fast_until):
            raise ValueError("请先连接真机并等待当前动作、校正或示教结束。")

    def _teach_grid(self, cell):
        self._check_vision_idle()
        with self.vision.lock:
            self.vision.fresh_frame()
            record = (self.vision.key(cell), self.vision.board_epoch)
        actual = self._read_all()
        if any(actual.get(axis) is None for axis in range(6)):
            raise ValueError("起点缺少舵机回读，无法记录棋盘路径。")
        self.vision_grid_record = record
        self.vision_record_invalid = False
        self.vision.mark_ms = self.vision.last_sample = None
        self.vision.route_record = True
        self.vision.set_task(f"正在示教 {cell}。缓慢移到张开夹爪可夹住方块的姿态，再点锁定并保存。", True)
        self._set_teaching(True)

    def _record_sparse_anchor(self, cell):
        if self.device is None or self.playback or self.corrections:
            raise ValueError("请连接真机，把夹爪固定在标定点再采集。")
        with self.vision.lock:
            self.vision.fresh_frame()
            self.vision.key(cell)
            if not self.vision.verified:
                raise ValueError("棋盘暂未核实，请减少遮挡。")
            board, epoch = self.vision.board, self.vision.board_epoch
        first = self._read_all()
        second = self._read_all()
        missing = [f"{i:03d}" for i in range(5) if first.get(i) is None or second.get(i) is None]
        if missing:
            raise ValueError(f"{'、'.join(missing)} 未回读，本次未保存。请重试。")
        moving = [f"{i:03d}" for i in range(5) if abs(first[i] - second[i]) > 8]
        if moving:
            raise ValueError(f"{'、'.join(moving)} 仍在变化，本次未保存。请扶稳夹爪再记录。")
        with self.vision.lock:
            if self.vision.board_epoch != epoch:
                raise ValueError("采集时棋盘或相机变化，请重试。")
            try:
                self.vision.fresh_frame()
                if not self.vision.verified:
                    raise ValueError("棋盘遮挡过多。请检查角点后再采集。")
                if not self.vision.anchors_here or self.vision.sparse.confirmed_at:
                    self.vision.archive(self.vision.sparse.path)
                self.vision.sparse.record(board, cell, [second[i] for i in range(5)])
                self.vision.anchors_here.add(cell)
                self.vision.placement_ok=False
            except OSError as error:
                raise ValueError(f"标定未保存：{error}") from error
        self.vision.clear_hover()
        self.vision.set_anchor_result(cell, "saved", f"{cell} 已记录到草稿。")
        self.vision.set_task(f"已记录 {cell} 的实测舵机姿态。")

    def _start_vision_home(self):
        self._check_vision_idle()
        home = self.state.settings["home_pose"]
        if len(home) != 6 or any(type(p) is not int or not 500 <= p <= 2500 for p in home):
            raise ValueError("默认姿态配置无效，请先在数字孪生页保存默认姿态。")
        current = self._read_all()
        if any(current.get(axis) is None for axis in range(5)):
            raise ValueError("复位前读不到 000–004 的完整位置，本次未发动作。")
        hold_guard.require([current, home])
        values = {axis: home[axis] for axis in range(5)}
        # 2500 ms made the slow old base stop short of a small target; 8 ms/P
        # with a 900 ms floor tracks it better and is still gentle.
        duration = min(6000, max(900, 8 * max(abs(current[i] - home[i]) for i in range(5))))
        self.corrections.clear()
        # 000 is the old-protocol bus servo; it ignores the grouped position
        # frame in practice, so send it alone.  The other four use one group.
        self._send_pose_group(values, duration)
        self._start_base_motion(values[0], duration)
        self.fast_axis = None
        self.fast_until = 0.0
        now = time.monotonic()
        if self.state.settings.get("closed_loop", True):
            # The base is accurate to a single frame; adding its readback error
            # again would overshoot.  Correct only 001-004 here.
            for axis in range(1, 5):
                self.corrections[axis] = {
                    "target": home[axis],
                    "due": now + duration / 1000.0 + axis_settle(axis),
                    "attempts": 0,
                }
        self.vision.clear_hover()
        self.vision.set_task("正在回默认位（000–004，闭环校正中，夹爪保持）。", True)
        self._watch(values,"复位",duration/1000+.8)
        self.vision_home_watch = {
            "targets": values,
            "after": now + duration / 1000.0 + 0.8,
            "until": now + duration / 1000.0 + 6.0,
        }
        self.state.add_log("视觉复位：000–004 → " + " ".join(str(home[i]) for i in range(5)))

    def _service_vision_home_watch(self):
        watch = self.vision_home_watch
        if watch is None:
            return
        now = time.monotonic()
        if now < watch["after"]:
            return
        if self.corrections and now < watch["until"]:
            return
        self.vision_home_watch = None
        with self.state.lock:
            actual = {axis: self.state.pulses[axis] for axis in range(5)}
        bad = [(axis, actual[axis], target) for axis, target in watch["targets"].items()
               if abs(actual[axis] - target) > axis_tolerance(axis)]
        if bad:
            detail = "、".join(f"{AXIS_NAMES[axis]} {value}→{target}"
                               for axis, value, target in bad)
            message = f"回默认位结束，仍有轴未到位：{detail}。夹爪保持不动。"
        else:
            message = "回默认位完成：000–004 已回读确认（含闭环），夹爪保持不动。"
        self.vision.set_task(message)
        self.state.add_log(message, "warn" if bad else "info")

    @staticmethod
    def _route_duration(previous, point):
        delta = max(abs(a - b) for a, b in zip(previous["pulses"][:5], point["pulses"][:5]))
        return min(2500, max(80, point["t"] - previous["t"], 8 * delta))

    def _start_route_hover(self, cell):
        self._check_vision_idle()
        plan = self.vision.reviewed_plan(cell)
        current = self._read_all()
        if any(current.get(axis) is None for axis in range(5)):
            raise ValueError("请等待 000–004 的实测位置均可读取。")
        jaw = self.state.settings["jaw"]
        points = plan["points"]
        pregrasp = plan["pregrasp"]
        steps = [("张开夹爪", {5: jaw["open"]}, 850, True)]
        issue = hold_guard.warning([current]+[p["pulses"] for p in points[:pregrasp+1]])
        if issue:
            raise ValueError(issue)
        start = points[0]["pulses"]
        gap = max(abs(current[i] - start[i]) for i in range(5))
        if any(abs(current[i] - start[i]) > axis_tolerance(i) for i in range(5)):
            duration = min(6000, max(1500, 10 * gap))
            steps.append(("回到示范路线起点", dict(enumerate(start)), duration, True))
        for index in range(1, pregrasp + 1):
            steps.append(("沿示范路线接近", dict(enumerate(points[index]["pulses"])),
                          self._route_duration(points[index - 1], points[index]), index == pregrasp))
        self._watch()
        self.vision.clear_hover_mark()
        self.vision.set_task(f"{cell} · 正在走向预抓取点", True)
        self.vision_job = {
            "steps": iter(steps), "due": 0, "check": None, "cell": cell,
            "hover": plan["id"], "anchor": points[pregrasp]["pulses"],
            "done": "已到预抓取点。目测夹爪是否对准方块，再点「抓取并回起点」。",
        }

    def _start_route_pick(self, cell):
        self._check_vision_idle()
        plan = self.vision.reviewed_route_hover(cell)
        current = self._read_all()
        if any(current.get(axis) is None for axis in range(5)):
            raise ValueError("请等待 000–004 的实测位置均可读取。")
        points = plan["points"]
        pregrasp = plan["pregrasp"]
        anchor = points[pregrasp]["pulses"]
        if any(abs(current[axis] - anchor[axis]) > axis_tolerance(axis) for axis in range(5)):
            raise ValueError("当前不在预抓取点。请重新试悬停，目测对准后再抓取。")
        jaw = self.state.settings["jaw"]
        opened, closed = int(jaw["open"]), int(jaw["closed"])
        if current.get(5) is None or abs(current[5]-opened)>30:
            raise ValueError("005 夹爪未确认张开，取消下降。请重新试悬停。")
        issue = hold_guard.warning([current]+[p["pulses"] for p in points[pregrasp+1:]]+
                                   [p["pulses"] for p in reversed(points)]+[plan["start"]])
        if issue:
            raise ValueError(issue)
        self._watch()
        grip = int(jaw.get("grip", closed - 60))
        pre = max(opened + 20, min(closed - 4, grip))
        steps = []
        # Keep smooth short segments together, check at each ~8 mm change.
        previous_z = hold_guard.z(anchor)
        for index in range(pregrasp + 1, len(points)):
            height = hold_guard.z(points[index]["pulses"])
            verify = abs(height-previous_z)>=8 or index == len(points)-1
            if verify:
                previous_z = height
            steps.append(("下降并夹取", dict(enumerate(points[index]["pulses"])),
                          self._route_duration(points[index - 1], points[index]), verify))
        steps.append(("夹紧方块", {5: pre}, 650, False))
        later = points[-1]
        for index in range(len(points) - 2, -1, -1):
            point = points[index]
            if max(abs(a - b) for a, b in zip(point["pulses"][:5], later["pulses"][:5])) == 0:
                later = point
                continue
            steps.append(("沿原路返回", dict(enumerate(point["pulses"])),
                          self._route_duration(point, later), False))
            later = point
        steps.append(("确认回到起点", dict(enumerate(plan["start"])), 150, True))
        self.vision.clear_hover()
        self.vision.set_task(f"{cell} · 正在下降、夹取并返回起点", True)
        self.vision_job = {
            "steps": iter(steps), "due": 0, "cell": cell,
            "check": ({**dict(enumerate(anchor)), 5: opened}, "下降前"),
            "open_jaw": opened, "grid": plan.get("grid"),
            "plan_pick": plan.get("pick"),
            "done": "已执行夹取并返回。请目测是否夹住；要放下时点「张开夹爪」。",
        }

    def _start_route_release(self):
        self._check_vision_idle()
        hold_guard.require([self._read_all()])
        jaw = self.state.settings["jaw"]
        self.vision.clear_hover()
        self.vision.set_task("正在张开夹爪。", True)
        self.vision_job = {"steps": iter([("张开夹爪", {5: jaw["open"]}, 850, False)]),
                           "due": 0, "check": None, "cell": "夹爪",
                           "done": "夹爪已张开。"}

    def _end_vision_pick(self, message, stop=False):
        self.vision_job = None
        self.vision.set_task(message)
        self.state.add_log(message, "warn" if stop else "info")
        if stop:
            self.vision.clear_hover()
            with self.state.lock:
                self.state.base_motion = None
            try:
                self._send(b"$DST!")
            except (OSError, serial.SerialException):
                pass

    def _service_vision_pick(self):
        job = self.vision_job
        if time.monotonic() < job["due"]:
            return
        if job["check"] is not None:
            values, name = job["check"]
            readback = {axis: self._read_base() if axis == 0 else self._read_axis(axis)
                        for axis in values}
            bad = [(axis, readback[axis], target) for axis, target in values.items()
                   if readback[axis] is None
                   or abs(readback[axis] - target) > axis_tolerance(axis)]
            if name in ("张开夹爪","下降前","下降并夹取") and 5 in values and not bad and abs(readback[5]-values[5])>30:
                bad.append((5,readback[5],values[5]))
            if bad:
                detail = "、".join(
                    f"{AXIS_NAMES[axis]} {actual if actual is not None else '未回读'}→{target}"
                    for axis, actual, target in bad)
                self._end_vision_pick(f"{name}回读超差或缺失：{detail}。动作停止。", stop=True)
                return
            if name in ("下降前","沿示范路线接近","回到示范路线起点","下降并夹取"):
                samples = job.setdefault("z_samples", [])
                samples.append(readback)
                try:
                    state = hold_guard.metrics(values, samples)
                except ValueError as error:
                    self._end_vision_pick(str(error), stop=True)
                    return
                if state["reason"]:
                    self._end_vision_pick(name+"中止 · "+state["reason"]+" · "+state["text"],stop=True)
                    return
                if len(samples)<3:
                    job["due"] = time.monotonic()+.14
                    return
                job.pop("z_samples")
                self.state.add_log(name+" · 三轮核对 · "+state["text"])
                if name in ("下降前","下降并夹取") and job.get("grid") is not None:
                    try:
                        with self.vision.lock:
                            self.vision.require_placement()
                            target = self.vision.target
                            if len(self.vision.frame[3].get(self.vision.color,()))>1 or (
                                    target and (target["cell"]!=job["cell"] or
                                    max(abs(u-v) for u,v in zip(target["grid"],job["grid"]))>.12)):
                                raise ValueError("目标移动或不唯一")
                    except ValueError as error:
                        self._end_vision_pick(name+"核对中止 · "+str(error),stop=True)
                        return
            job["check"] = None
        if job.get("grip_stage") is not None:
            self._service_grip(job)
            return
        step = next(job["steps"], None)
        if step is None:
            if "hover" in job:
                try:
                    self.vision.mark_route_hover(job["cell"], job["hover"])
                    self._watch(job.get("anchor"),"悬停")
                except ValueError as error:
                    self._end_vision_pick(str(error), stop=False)
                    return
            result = job.get("done", "取物序列完成。请观察物块是否夹稳。")
            if job.get("grip_ok") is False:
                result = "回到路线起点，但夹爪完全闭合，没夹到方块。"
            details = " ".join(part for part in (job.get("tip_message"), job.get("grip_message"))
                               if part)
            self._end_vision_pick(f"{job['cell']} · {result}" + ((" " + details) if details else ""))
            return
        name, values, duration, verify = step
        if name == "夹紧方块":
            planned = job.get("plan_pick")
            actual = [self.state.pulses[axis] for axis in range(5)]
            if planned:
                tip = firmware_tip(actual)
                delta = [tip[index] - planned[index] for index in range(3)]
                total = math.sqrt(sum(value * value for value in delta))
                job["tip_message"] = (
                    f"终点误差（模型）ΔX {delta[0]:+.1f} / ΔY {delta[1]:+.1f} / "
                    f"ΔZ {delta[2]:+.1f} mm，合计 {total:.1f} mm。")
                self.state.add_log(job["tip_message"])
            job["grip_stage"] = {"phase": "pre", "pre": int(values[5]),
                                 "squeeze": int(self.state.settings["jaw"].get("squeeze", 8))}
        self._send_pose_group(values, duration)
        if name=="下降并夹取" and verify:
            values = {**values, 5: job["open_jaw"]}
        if 0 in values:
            self._start_base_motion(values[0], duration)
        job["due"] = time.monotonic() + duration / 1000 + (0.45 if verify else 0)
        job["check"] = (values, name) if verify else None
        self.vision.set_task(f"{job['cell']} · {name}", True)

    def _service_grip(self, job):
        """Two-stage close: pre-grip, then a small squeeze; read the jaw back."""
        stage = job["grip_stage"]
        jaw = self._read_axis(5)
        if jaw is None:
            self._end_vision_pick("夹紧后读不到夹爪位置，动作停止。", stop=True)
            return
        cfg = self.state.settings.get("jaw", {})
        opened = int(cfg.get("open", 1240))
        closed = int(cfg.get("closed", 1444))
        squeeze = int(stage.get("squeeze", 8))
        if stage["phase"] == "pre":
            contact = jaw if jaw <= stage["pre"] - 6 else None
            second = min(closed, jaw + squeeze) if contact is not None else closed
            self._send(protocol.position(5, second, 400).encode("ascii"))
            stage.update(phase="settle", second=second, contact=contact)
            job["due"] = time.monotonic() + 0.4
            self.vision.set_task(f"{job['cell']} · 软夹 P{second}", True)
            return
        held = jaw < closed - 8
        span = max(1, closed - opened)
        opening = max(0.0, min(1.0, (closed - jaw) / span))
        if held:
            contact = stage.get("contact")
            if contact is None:
                contact = max(opened, min(closed, jaw - squeeze))
            cfg["grip"] = contact
            save_settings(self.state.settings)
            message = (f"检测到闭合受阻，需目测：夹爪 P{jaw}（开度 {opening:.0%}），"
                       f"软夹目标 P{stage['second']}，下次预夹 P{contact}。")
        else:
            message = "夹爪完全闭合，没夹到方块。"
        job["grip_ok"] = held
        job["grip_message"] = message
        job["grip_stage"] = None
        job["due"] = time.monotonic()
        self.state.add_log(message, "info" if held else "warn")
        self.vision.set_task(message, True)

    trial_lab = None  # 仅历史 FakeSerial 回归注入，HTTP 不开放旧实验。
    calibration = None

    def _start_playback(self, speed: float = 1.0, firmware=False, smooth=False, native=False, trial=None,
                        stream=False, tier=None) -> None:
        if self.device is None or self.state.teaching or self.playback or self.vision_home_watch:
            self.state.add_log("请先连接并结束示教、复位或复现。", "warn")
            return
        try:
            issue = hold_guard.warning(p for _,p in self.last_recording)
            if issue:
                raise ValueError(issue)
            events = []
            info = None
            if trial and (self.trial_lab is None or not native or self.state.port!="COM13" or self.corrections or
                          self.state.record_active or self.state.base_motion is not None):
                raise ValueError("请等待 COM13 处于空闲，停止示教、复位及校正")
            if stream:
                if firmware or smooth or native or trial:
                    raise ValueError("平滑连续与其他复现方式互斥")
                points, events, info = playback.plan(self.last_recording, "stream", tier=tier)
            elif native:
                if firmware or smooth or self._probe_ip()!=2:
                    self.state.add_log("长段对照需要 IP2，未发送动作", "warn")
                    return
                if trial:
                    profile, shift, _ = trial
                    points, events = self.trial_lab.approved_plan(self.last_recording, trial)
                else:
                    points, events, _ = playback.plan(self.last_recording, "native")
                info = dict(duration_ms=points[-1][0])
            elif firmware:
                points, _, _ = playback.plan(self.last_recording, "board_ip2" if smooth else "board_ip1")
                if smooth and self._probe_ip() != 2:
                    self.state.add_log("柔顺模式需要 IP2，未下发动作。", "warn")
                    return
                if not smooth and not self._probe_ip():
                    self.state.add_log("未检测到 IP1 或 IP2 插补固件，未回位或复现。请先刷入新版，或选普通倍率。", "warn")
                    return
            else:
                points, _, _ = playback.plan(self.last_recording, "group", speed=float(speed),
                                             calibration=self.calibration)
            if native:
                native_replay.check_events(points[0][1], events)
            if stream:
                start0 = [int(x) for x in self.last_recording[0][1]]
                smooth_motion.check_events(start0, events, smooth_motion.load_params(smooth_motion.PARAMS_FILE, tier=tier))
            issue = hold_guard.warning(p for _,p in points)
            if issue:
                raise ValueError(issue)
            self._watch()
        except (ValueError, TypeError) as error:
            self.state.add_log(f"无法复现：{error}", "warn")
            return
        self.corrections.clear()
        self.fast_until = 0.0
        self.playback = {
            "firmware": firmware, "smooth": smooth, "native": native, "stream": stream, "tier": tier,
            "events": events, "trial": trial, "info": info,
            "duration_ms": int((info or {}).get("duration_ms", points[-1][0])),
            "late_abort": float(((info or {}).get("params") or {}).get("late_abort_ms", 35)) / 1000.0,
            "nominal_end": list(self.last_recording[-1][1]),
            "points": points, "index": 1, "phase": "preflight", "measured": [],
            "t0": time.monotonic(), "read_after": 0., "poll_axis": 1, "misses": 0, "late_ms": 0,
        }
        with self.state.lock:
            self.state.playing = True
            self.state.native_active = native
            self.state.stream_active = stream
            if native or stream:
                self.state.native_trace.clear()
            self.state.run_end = None
            self.state.last_endpoint = None
        if stream:
            self.state.add_log(
                f"平滑连续（{info.get('tier')} 档） · {info['events']} 个发送时刻 · {info['chunks']} 块指令 · "
                f"计划共 {info['duration_ms']/1000:.1f} 秒（另计回起点）")
            return
        moves = sum(a[1] != b[1] for a,b in zip(points, points[1:]))
        hold_ms = sum(b[0]-a[0] for a,b in zip(points, points[1:]) if a[1] == b[1])
        mode = ("STM32 柔顺插补" if smooth else "STM32 插补") if firmware else "电脑长段对照" if native else "连贯复现"
        if trial:
            mode=f"002 标定 {profile} · 补偿 {shift:+d} P · 原始目标 {points[-1][1][2]} P"
        self.state.add_log(f"{mode} · {moves} 段运动，含停留 {hold_ms/1000:.1f} 秒，"
                           f"计划共 {points[-1][0]/1000:.1f} 秒（另计回起点）")

    def _cancel_playback(self, reason: str) -> None:
        if self.playback is None:
            return
        if self.tap is not None:
            self.tap.fail("复现", reason)
        self.playback = None
        with self.state.lock:
            self.state.playing = False
            self.state.board_target = None
            self.state.run_end = None
            self.state.native_active = False
            self.state.stream_active = False
            self.state.last_endpoint = "复现中止，未取得完整终点数据"
            self.state.base_motion = None
        self._send(b"$DST!")
        self.state.add_log(f"已停止复现（{reason}）", "warn")

    def _play_segment(self, pb, previous, target, duration):
        # 000 不进组帧。保持协议间隔，不使用点动的底座缩时策略。
        changed = {i: p for i, p in enumerate(target) if p != previous[i]}
        if 0 in changed:
            base = changed.pop(0)
            self._send(protocol.position(0, base, duration).encode("ascii"))
            self._start_base_motion(base, duration)
            time.sleep(0.03)
        if changed:
            self._send_pose_group(changed, duration)
        now = time.monotonic()
        pb["read_after"] = now + .025
        # Rebase at the actual write. Never squeeze late segments together.
        pb["t0"] = now + duration / 1000

    def _board_tick(self, pb, now):
        """One bounded transaction per loop; service stop/disconnect between packets."""
        if now < pb["t0"]:
            return
        if pb["phase"] == "upload":
            try:
                frame, ack = next(pb["packets"])
            except (ValueError, StopIteration) as error:
                self._cancel_playback(f"上传预检失败：{error}")
                return
            if ack not in self._query(frame, .11, False):
                self._cancel_playback("STM32 未确认插补数据，已取消")
                return
            if ack == protocol.IP_GO:
                pb.update(phase="board", deadline=now+pb["points"][-1][0]/1000.+1.0)
                with self.state.lock:
                    self.state.board_target = pb["points"][0][1]
                    self.state.run_end = now+pb["points"][-1][0]/1000.
                self.state.add_log("STM32 正在插补 · 画面显示计划位置，结束后回读")
            return
        if now > pb["deadline"]:
            self._cancel_playback("板上执行超时")
            return
        reply = self._query(protocol.IPQ, .105, False)
        if b"@IPDONE!" in reply:
            pb.update(phase="finish", measured=[], t0=time.monotonic()+.45, checks=[])
            self.state.add_log("板上运行结束，正在核对终点，请稍候")
            with self.state.lock:
                self.state.board_target = None
            return
        try:
            pose = protocol.ip_target(reply)
        except ValueError as error:
            self._cancel_playback(str(error))
            return
        if pose is None:
            self._cancel_playback("板上插补中断或状态丢失，请核对实物")
            return
        with self.state.lock:
            self.state.board_target = pose
        pb["t0"] = now + .075



    def _native_tick(self, pb, now):
        # Fixed reference clock. Reserve separate slots for 000 and group frames.
        # One operation per iteration so stop/disconnect stay serviceable.
        ix = pb["sent"]
        if pb.get("trial") and now-pb.get("last_elbow",pb["epoch"])>.60:
            self._cancel_playback("002 超过 600 ms 无有效回读，放弃本轮标定")
            return
        event = pb["events"][ix] if ix < len(pb["events"]) else None
        due = pb["epoch"] + event[0]/1000. if event else pb["until"]
        if now >= due:
            if event is None:
                pb.update(phase="finish", t0=now+.45, measured=[], checks=[])
                return
            if now - due > pb.get("late_abort", .035):
                self._cancel_playback("平滑连续调度超时，停止后续动作" if pb.get("stream") else "电脑长段调度超时，停止后续动作")
                return
            if now < pb["quiet"]:
                return
            frames=[protocol.position(axis, pulse, dt) for axis,pulse,dt in event[1]]
            if len(frames)==1:
                self._send(frames[0].encode("ascii"))
            else:
                self._send_group(frames)
            sent=time.monotonic()
            pb["sent"]+=1
            pb["quiet"]=sent+.030
            pb["first_read"]=True
            pb["late_ms"]=max(pb["late_ms"], round(1000*(sent-due)))
            pb["until"]=max(pb["until"],sent+max(v[2] for v in event[1])/1000.)
            with self.state.lock:
                for axis,pulse,duration in event[1]:
                    self.state.native_trace.append([round((sent-pb["epoch"])*1000),"target",axis,pulse,duration])
            return
        if now < pb["quiet"] or due-now < .080:
            return
        # IP2: avoid polling 000 first after a target frame. Swap adjacent
        # reads only, carrying the deferred base across short read windows.
        if pb.pop("base_pending", False):
            axis=0
        elif pb.get("first_read") and pb["poll_axis"]==0:
            axis=1
            pb["poll_axis"]=2
            pb["base_pending"]=True
        else:
            axis=pb["poll_axis"]
            pb["poll_axis"]=(axis+1)%6
        pb["first_read"]=False
        # IP2 gives canonical #000Pdddd! directly. No slow diagnostic in flight.
        value=self._read_axis(axis,.040)
        done=time.monotonic()
        if value is not None and not 500 <= value <= 2500:
            self._cancel_playback("回读超出有效位置范围")
            return
        pb["misses"]=pb["misses"]+1 if value is None else 0
        pb["axis_miss"][axis]=pb["axis_miss"][axis]+1 if value is None else 0
        with self.state.lock:
            self.state.native_trace.append([round((done-pb["epoch"])*1000),"read",axis,value,None])
        if pb.get("trial") and axis==2 and value is not None:
            pb["last_elbow"]=done
            ref=np.interp((done-pb["epoch"])*1000-native_replay.BASE_LEAD_MS,
                          *pb["elbow_ref"])
            pb["off_track"]=pb.get("off_track",0)+1 if abs(value-ref)>95 else 0
            if pb["off_track"]>=2:
                self._cancel_playback("肘轴连续偏离计划超过 95 P，停止标定")
                return
        if pb["misses"]>=3 or pb["axis_miss"][axis]>=3:
            self._cancel_playback("平滑连续回读连续失败" if pb.get("stream") else "长段对照回读连续失败")

    def _trace_endpoint(self, pb, axis, value):
        if pb.get("stream"):
            stamp = round((time.monotonic() - pb["epoch"]) * 1000)
            with self.state.lock:
                self.state.native_trace.append([stamp, "endpoint", axis, value, None])

    def _service_playback(self) -> None:
        pb = self.playback
        if pb is None or self.device is None:
            return
        now = time.monotonic()
        if pb["phase"] in ("native", "stream"):
            self._native_tick(pb,now)
            return
        if pb["phase"] in ("upload", "board"):
            self._board_tick(pb, now)
            return
        remaining = pb["t0"] - now
        if remaining > 0:
            # One short read per iteration. The slower $BUS diagnostic runs at rest.
            if remaining > .065 and now >= pb["read_after"]:
                axis = pb["poll_axis"]
                # Reserve time for the 20 ms serial read timeout and dispatch.
                value = self._read_axis(axis, min(PRAD_TIMEOUT, remaining - .030))
                pb["poll_axis"] = 1 + axis % 5
                pb["misses"] = pb["misses"] + 1 if value is None else 0
                if pb["misses"] >= 3:
                    self._cancel_playback("连续三次回读失败")
            return
        if remaining < -1.0:
            self._cancel_playback("调度中断超过 1 秒，请检查连接")
            return
        points = pb["points"]
        phase = pb["phase"]
        if phase != "move":
            # Yield to the command queue between reads, including before motion.
            measured = pb["measured"]
            if pb.get("extra_axes"):
                axis = pb["extra_axes"].pop(0)
                value = self._read_axis(axis) if axis else self._read_base()
                if value is None or not 500 <= value <= 2500:
                    self._cancel_playback(f"{axis:03d} 缺少有效位置回读")
                    return
                pb["series"][axis].append(value)
                self._trace_endpoint(pb, axis, value)
                if pb["extra_axes"]:
                    pb["t0"] = time.monotonic() + .09
                return
            if len(measured) < 6:
                axis = len(measured)
                value = self._read_axis(axis) if axis else self._read_base()
                if value is None or not 500 <= value <= 2500:
                    self._cancel_playback(f"{axis:03d} 缺少有效位置回读")
                    return
                measured.append(value)
                if phase == "finish":
                    self._trace_endpoint(pb, axis, value)
                return
            start = points[0][1]
            if phase == "preflight":
                if pb.get("trial") and any(abs(p-x)>tol for p,x,tol in
                        zip(measured,start,(24,18,18,30,24,60))):
                    self._cancel_playback("标定前请先回默认姿态，核对起点")
                    return
                try:
                    issue = hold_guard.warning([measured, start])
                    if issue:
                        raise ValueError(issue)
                    duration = teach_motion.approach_ms(measured, start)
                except ValueError as error:
                    self._cancel_playback(str(error))
                    return
                self._play_segment(pb, measured, start, duration)
                pb.update(phase="start", measured=[], t0=pb["t0"] + .35)
                return
            if phase == "finish" and (pb["firmware"] or pb.get("native") or pb.get("stream")):
                # At most one read per poll. Allow stop/disconnect between samples.
                if "series" not in pb:
                    pb["checks"].append(measured.copy())
                    if len(pb["checks"]) < 3:
                        pb.update(measured=[], t0=time.monotonic()+.09)
                        return
                    series = [list(row) for row in zip(*pb["checks"])]
                    extra = [i for i, row in enumerate(series)
                             if max(row)-min(row) > (25 if i == 0 else 8)]
                    if extra and pb.get("stream"):
                        pb.update(series=series, extra_axes=extra * 3, t0=time.monotonic()+.09)
                        return
                else:
                    series = pb.pop("series")
                measured = [round(float(np.median(row))) for row in series]
                span = [max(row)-min(row) for row in series]
                for axis, row in enumerate(series):
                    if len(row) > 3:
                        self.state.add_log(f"终点追加回读 {axis:03d} 共 {len(row)-3} 次，"
                                           f"最终极差 {span[axis]} P，中位 {measured[axis]} P", "warn")
                if not pb.get("stream"):
                    self.state.add_log("终点三轮回读极差 P · "+" ".join(f"{i:03d}={d}" for i,d in enumerate(span)),
                                       "warn" if max(span)>4 else "info")
            target = start if phase == "start" else points[-1][1]
            if phase == "finish" and pb.get("nominal_end"):
                target = pb["nominal_end"]
            errors = [v - p for v, p in zip(measured, target)]
            report = " ".join(f"{i:03d}={err:+d}" for i, err in enumerate(errors))
            bad = any(abs(err) > axis_tolerance(i) for i, err in enumerate(errors))
            if phase == "finish" and pb.get("stream") and bad:
                cfg = (pb.get("info") or {}).get("params") or {}
                fix = smooth_motion.endpoint_fix(measured, target, cfg, round_index=pb.get("fix_done", 0))
                if fix:
                    try:
                        issue = hold_guard.warning([measured, target])
                        if issue:
                            raise ValueError(issue)
                    except ValueError as error:
                        self._cancel_playback(str(error))
                        return
                    wait_ms = 0
                    stamp = round((time.monotonic() - pb.get("epoch", time.monotonic())) * 1000)
                    for axis, pulse, duration in fix:
                        if axis == 0:
                            duration = max(smooth_motion.BASE_MIN_MS, duration)
                        if not self._safe_target({axis: pulse}):
                            self._cancel_playback("终点补发目标超出关节范围")
                            return
                        self.device.reset_input_buffer()
                        self._write(protocol.position(axis, pulse, duration).encode("ascii"))
                        if axis == 0:
                            self._start_base_motion(pulse, duration)
                        with self.state.lock:
                            self.state.native_trace.append([stamp, "target", axis, pulse, duration])
                        time.sleep(0.03)
                        wait_ms = max(wait_ms, duration)
                    pb["fix_done"] = pb.get("fix_done", 0) + 1
                    now = time.monotonic()
                    pb.update(phase="finish", measured=[], checks=[],
                              t0=now + wait_ms / 1000.0 + .45,
                              read_after=now + wait_ms / 1000.0 + .12,
                              poll_axis=1, misses=0)
                    self.state.add_log("终点闭环补发 %d 次（误差 %s）· %s · %.1f 秒后复核" % (
                        pb["fix_done"], report, " ".join(f"{a:03d}→{p}/{d}ms" for a, p, d in fix),
                        wait_ms / 1000.0))
                    return
            if phase == "start":
                if bad or (pb.get("trial") and abs(errors[2])>8):
                    self._cancel_playback("起点偏差过大，实测减目标 P · " + report)
                    return
                check = hold_guard.metrics(target,[measured])
                if check["reason"]:
                    self._cancel_playback(check["reason"]+" · "+check["text"])
                    return
                self.state.add_log("起点核对通过，实测减目标 P · " + report)
                if pb.get("native") or pb.get("stream"):
                    if pb.get("trial"):
                        pb["start_errors"]=errors
                        pb["elbow_ref"]=([x[0] for x in points],[x[1][2] for x in points])
                    if pb.get("stream"):
                        until=now+(pb["duration_ms"]+smooth_motion.BASE_LEAD_MS)/1000.
                        pb.update(phase="stream",epoch=now,until=until,quiet=now,sent=0,axis_miss=[0]*6)
                        label=f"平滑连续（{pb.get('tier')} 档）"
                    else:
                        until=now+(points[-1][0]+native_replay.BASE_LEAD_MS)/1000.
                        pb.update(phase="native",epoch=now,until=until,quiet=now,sent=0,axis_miss=[0]*6)
                        label="电脑长段对照"
                    with self.state.lock:
                        self.state.run_end=until
                    self.state.add_log(f"{label} · {len(pb['events'])} 个发送时刻 · 运行中分轴回读")
                elif pb["firmware"]:
                    pb.update(phase="upload", packets=board_flow.packets(points), t0=now)
                else:
                    pb.update(phase="move", measured=[])
                return
            if self.tap is not None:
                self.tap.result = not bad
                if bad:
                    self.tap.fail("终点", report)
            self.playback = None
            self._watch(target,"复现终点",.15)
            with self.state.lock:
                self.state.playing = False
                self.state.run_end = None
                self.state.native_active = False
                self.state.stream_active = False
                self.state.last_endpoint = ("终点偏差超限" if bad else "示教复现完成") + "，实测减目标 P · " + report
                self.state.checked_end = (time.monotonic(), list(measured))
            if not pb["firmware"]:
                self.state.add_log(f"运动段调度最大延迟 {pb['late_ms']} ms（电脑端）")
            if abs(errors[5])>=20:
                self.state.add_log(f"005 夹爪偏差 {errors[5]:+d} P，未额外夹紧。请核对夹爪开合标定。", "warn")
            self.state.add_log(("终点偏差超限" if bad else "示教复现完成")
                               + "，实测减目标 P · " + report, "warn" if bad else "info")
            if pb.get("trial"):
                label,offset,version=pb["trial"]
                try:
                    samples=list(self.state.native_trace)
                    row=self.trial_lab.result(self.last_recording,samples,'C' if label=='R' else label,offset,errors,span,
                                         pb["start_errors"],pb["late_ms"])
                    if label=='R':
                        last=self.trial_lab.status(self.last_recording)
                        row['repeat_of']=last['baseline'][-1] if last.get('restore_c') else version
                    self.trial_lab.save(row,samples,pb["checks"],self.last_recording)
                    self.state.add_log(f"已保存 {label} 组 · 002 残差 {errors[2]:+d} P · 疑似停顿 {len(row['stalls'])} 次 / {row['stall_ms']} ms · "+self.trial_lab.status(self.last_recording)["note"])
                except (OSError,ValueError,KeyError,TypeError,IndexError) as err:
                    self.state.add_log(f"本轮未纳入标定：{err}","warn")
            return
        i = pb["index"]
        if points[i-1][1] != points[i][1]:
            pb["late_ms"] = max(pb["late_ms"], round(-remaining * 1000))
        # The target is sent at the beginning of its own interval.
        self._play_segment(pb, points[i-1][1], points[i][1], points[i][0] - points[i-1][0])
        pb["index"] += 1
        if pb["index"] == len(points):
            pb.update(phase="finish", measured=[], t0=pb["t0"] + .35)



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
            config.apply_settings(self.state.settings, settings)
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

    def __init__(self, state: SharedState, vision=None):
        super().__init__(daemon=True, name="jibot-render")
        self.state = state
        self.vision = vision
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
        names = ["cam_board"] + [f"cam_block{index}" for index in range(8)]
        self.mocap = {name: int(self.model.body(name).mocapid[0]) for name in names}
        colors = ("红色", "黄色", "绿色", "蓝色")
        self.block_slots = {
            color: [self.mocap[f"cam_block{index}"] for index in range(8)
                    if index // 2 == position]
            for position, color in enumerate(colors)
        }
        self.jaw_motion = JawKinematics(self.model)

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
        # Camera-scene twin: a 9x12 board and up to eight coloured blocks.  The
        # board/blocks are mocap bodies updated from the live camera detection;
        # they never collide with the arm.
        tree.find("compiler").set("texturedir", (BASE / "sim_assets").as_posix())
        asset = tree.find("asset")
        if asset is None:
            asset = ET.SubElement(tree.getroot(), "asset")
        ET.SubElement(asset, "texture", name="cam_board_tex", type="2d", file="board.png")
        ET.SubElement(asset, "material", name="cam_board_mat", texture="cam_board_tex",
                      specular="0.05", shininess="0.2")
        # Plain edge material: the checker texture mapped onto a box's side
        # faces shows the whole 9x12 image compressed into the thickness,
        # which read as a stack of thin sheets.  The visible sides get a
        # solid colour instead.
        ET.SubElement(asset, "material", name="cam_board_edge", rgba="0.84 0.82 0.76 1",
                      specular="0.04", shininess="0.15")
        for key, rgba in (("red", "0.80 0.12 0.12 1"), ("yellow", "0.95 0.82 0.18 1"),
                          ("green", "0.20 0.70 0.32 1"), ("blue", "0.20 0.42 0.90 1")):
            ET.SubElement(asset, "material", name=f"cam_block_{key}", rgba=rgba,
                          specular="0.15", shininess="0.3")
        half_x, half_y = 0.081, 0.162
        self.board_cell = 22.5
        if self.vision is not None:
            with self.vision.lock:
                try:
                    fit = self.vision.sparse._fit()
                except ValueError:
                    fit = None
            if fit is not None:
                matrix = fit["matrix"]
                origin = np.asarray([0.0, 0.0, 1.0]) @ matrix
                length_x = float(np.linalg.norm(
                    np.asarray([9.0, 0.0, 1.0]) @ matrix - origin))
                length_y = float(np.linalg.norm(
                    np.asarray([0.0, 12.0, 1.0]) @ matrix - origin))
                if length_x > 20 and length_y > 20:
                    # A chessboard has square cells.  The firmware fit gives
                    # different x/y scales (about 18 vs 27 mm), which made the
                    # box 1:2 while the 9x12 texture is 3:4.  Use one square
                    # pitch for both the board and the block placement.
                    self.board_cell = (length_x / 9.0 + length_y / 12.0) / 2.0
                    half_x = 9.0 * self.board_cell / 2000.0
                    half_y = 12.0 * self.board_cell / 2000.0
        # A real board is a solid slab: a 1 mm printed top face on a 15 mm
        # body, so the edge reads as one cuboid instead of a textured sheet.
        board = ET.SubElement(world, "body", name="cam_board", mocap="true", pos="0 0 -1")
        ET.SubElement(board, "geom", name="cam_board_face", type="box",
                      size=f"{half_x:.4f} {half_y:.4f} 0.0005", pos="0 0 0.0075",
                      material="cam_board_mat", contype="0", conaffinity="0")
        ET.SubElement(board, "geom", name="cam_board_geom", type="box",
                      size=f"{half_x:.4f} {half_y:.4f} 0.0075", pos="0 0 -0.0005",
                      material="cam_board_edge", contype="0", conaffinity="0")
        for index in range(8):
            color = ("red", "yellow", "green", "blue")[index // 2]
            block = ET.SubElement(world, "body", name=f"cam_block{index}", mocap="true",
                                  pos="0 0 -1")
            ET.SubElement(block, "geom", type="box", size="0.0125 0.0125 0.0125",
                          material=f"cam_block_{color}", contype="0", conaffinity="0")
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
                    # 夹爪夹到物体时会骤停，速度外推会造成虚假的过冲。
                    if axis == 5:
                        values.append(self.state.pulses[axis])
                        continue
                    # 其余轴按采样时刻和速度外推到“现在”。
                    cap = base_cap if axis == 0 else 0.12
                    age = min(cap, max(0.0, now - self.state.pulse_time[axis]))
                    values.append(self.state.pulses[axis] + self.state.pulse_slope[axis] * age)
                if self.state.board_target is not None:
                    values = self.state.board_target
                targets = np.clip(np.array(values, dtype=float), 500.0, 2500.0)
                settings = json.loads(json.dumps(self.state.settings))
                teaching = self.state.teaching
            # 指数平滑，只补一帧左右的回读间隔；tau 越小越跟手、越大越顺。
            tau = 0.015 if teaching else 0.02
            alpha = 1.0 - math.exp(-dt / tau)
            self.display += (targets - self.display) * alpha
            sim = self.vision.simulated_pose(now,settings["jaw"]["open"]) if self.vision else None
            if sim is not None:
                self.display[:] = sim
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

    def _sync_scene(self) -> None:
        """Place the camera board/blocks in the MuJoCo world.

        The four-point calibration gives grid -> gripper-tip xyz in mm; the
        camera board homography gives each detected block's grid position.
        """
        vision = self.vision
        if vision is None:
            return
        import cv2

        data = self.data
        board_id = self.mocap["cam_board"]
        with vision.lock:
            board = vision.board if vision.verified else None
            sparse = vision.sparse
            frame = vision.frame if vision.frame and time.monotonic()-vision.frame[0]<0.8 else None
            boxes = {color: list(items) for color, items in
                     ((frame[3] if frame else {}) or {}).items()}
            try:
                fit = sparse._fit()
            except ValueError:
                fit = None
        if fit is None or board is None or (board.columns,board.rows)!=(9,12) or sparse.dimensions!=[9,12]:
            data.mocap_pos[board_id] = [0.0, 0.0, -1.0]
            for slots in self.block_slots.values():
                for slot in slots:
                    data.mocap_pos[slot] = [0.0, 0.0, -1.0]
            return
        # The board sits in the arm base frame, so it is known from the saved
        # calibration even before the camera re-registers its corners; only
        # block positions need the live image-to-grid homography.
        if board is None:
            for slots in self.block_slots.values():
                for slot in slots:
                    data.mocap_pos[slot] = [0.0, 0.0, -1.0]
        matrix = fit["matrix"]

        def grid_to_mm(gx, gy):
            return np.asarray([gx, gy, 1.0]) @ matrix

        origin = grid_to_mm(0.0, 0.0)
        ex = grid_to_mm(9.0, 0.0) - origin
        ey = grid_to_mm(0.0, 12.0) - origin
        length_x = float(np.linalg.norm(ex))
        length_y = float(np.linalg.norm(ey))
        if length_x < 20 or length_y < 20:
            return
        # The affine fit is not perfectly orthogonal and its plane is tilted a
        # few degrees in the arm frame.  Keep the board flat on the table and
        # build a right-handed orthonormal basis from the horizontal axes, so
        # the slab renders as one cuboid and blocks stay on its cells.
        ex = np.array([ex[0], ex[1], 0.0])
        ey = np.array([ey[0], ey[1], 0.0])
        ex /= max(1e-9, float(np.linalg.norm(ex)))
        ey /= max(1e-9, float(np.linalg.norm(ey)))
        ey -= ex * float(ex @ ey)
        ey /= max(1e-9, float(np.linalg.norm(ey)))
        # Keep the grid -> world axes from the fit for block positions.  The
        # right-handed basis may flip one axis for the body quat, but placing
        # blocks in that flipped frame would mirror them across the board.
        gx_axis, gy_axis = ex.copy(), ey.copy()
        ez = np.cross(ex, ey)
        if ez[2] < 0.0:
            ey = -ey
            ez = -ez
        center = grid_to_mm(4.5, 6.0) / 1000.0
        board_z = 0.008
        data.mocap_pos[board_id] = [float(center[0]), float(center[1]), board_z]
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, np.column_stack([ex, ey, ez]).reshape(9))
        data.mocap_quat[board_id] = quat
        board_top = board_z + 0.008
        used = {color: 0 for color in self.block_slots}
        hot = boxes.items() if board is not None else ()
        for color, items in hot:
            slots = self.block_slots.get(color) or []
            for x, y, w, h in items:
                if used[color] >= len(slots):
                    break
                grid = cv2.perspectiveTransform(
                    np.float64([[[x + w / 2.0, y + h / 2.0]]]), board.image_to_grid)[0, 0]
                # Place blocks on the same square-pitch board, not on the
                # skewed fit axes, so they land on the drawn cells.
                center_mm = grid_to_mm(4.5, 6.0)
                point = (center_mm
                         + (float(grid[0]) - 4.5) * self.board_cell * gx_axis
                         + (float(grid[1]) - 6.0) * self.board_cell * gy_axis) / 1000.0
                slot = slots[used[color]]
                used[color] += 1
                data.mocap_pos[slot] = [float(point[0]), float(point[1]),
                                        board_top + 0.0125]
        for color, slots in self.block_slots.items():
            for slot in slots[used[color]:]:
                data.mocap_pos[slot] = [0.0, 0.0, -1.0]

    def _render(self, settings: dict) -> bytes:
        pulses = self.display
        data = self.data
        for axis in range(5):
            values = settings["axes"][f"{axis:03d}"]
            deg = values["sign"] * (pulses[axis] - values["zero"]) / max(0.01, values["ppd"])
            data.qpos[self.joint_addr[f"axis{axis:03d}"]] = math.radians(deg)
        self.jaw_motion.apply(data.qpos, pulses[5], settings)
        self._sync_scene()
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
    vision: VisionStation = None   # type: ignore[assignment]
    endpoint_check = EndpointCheck()

    def log_message(self, format, *args):  # noqa: A002 - 标准签名
        pass

    # --- 静态文件 ---------------------------------------------------------
    def do_GET(self) -> None:  # noqa: N802
        path = self.path.split("?", 1)[0]
        if path == "/stream":
            self._stream()
            return
        if path == "/api/native-trace":
            with self.state.lock:
                samples = list(self.state.native_trace)
            self._json({"columns":["elapsed_ms","kind","axis","pulse","duration_ms"],"samples":samples})
            return
        if path == "/api/state":
            self._json(self.state.snapshot())
            return
        if path == "/api/vision":
            snapshot = self.vision.snapshot()
            snapshot["vlm"] = vlm_agent.status()
            self._json(snapshot)
            return
        if path == "/vision/frame":
            with self.vision.lock:
                try:
                    data = self.vision.fresh_frame()[2]
                except ValueError:
                    self.send_error(404)
                    return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)
            return
        if path == "/api/ports":
            ports = [{"device": p.device, "description": p.description or ""}
                     for p in sorted(list_ports.comports(), key=lambda p: p.device)]
            self._json({"ports": ports, "preferred": self.state.settings.get("port", "")})
            return
        if path == "/api/report":
            self._json(twin_report.snapshot(BASE))
            return
        if path == "/api/smooth":
            query = parse_qs(urlparse(self.path).query)
            tier = (query.get("tier") or [None])[0] or None
            try:
                _, _, info = playback.plan(self.bridge.last_recording, "stream", tier=tier)
            except ValueError as error:
                self._json({"ok": False, "error": str(error)}, status=400)
                return
            self._json(dict(info, ok=True))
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
            if not isinstance(body, dict):
                raise ValueError("请求须为 JSON 对象。")
            if self.vision and self.vision.simulation is not None and path not in (
                    "/api/view", "/api/stop", "/api/disconnect"):
                raise ValueError("MuJoCo 正在试播，请等画面恢复跟随。")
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
            elif path == "/api/teach/native":
                if body.get("confirmed") is not True or body.get("unloaded") is not True:
                    raise ValueError("请先确认空载和路径净空。")
                self.bridge.submit("replay", speed=.5, native=True)
                self._json({"ok": True})
            elif path == "/api/teach/smooth":
                if body.get("confirmed") is not True:
                    raise ValueError("请先确认整条路径和首尾停留调整。")
                self.bridge.submit("replay", speed=.5, firmware=True, smooth=True)
                self._json({"ok": True})
            elif path == "/api/teach/stream":
                if body.get("confirmed") is not True:
                    raise ValueError("请先确认空载、路径净空和首尾等待调整。")
                tier = body.get("tier") or "standard"
                if tier not in smooth_motion.TIERS:
                    raise ValueError(f"未知平滑参数档：{tier}")
                self.bridge.submit("replay", speed=1.0, stream=True, tier=tier)
                self._json({"ok": True})
            elif path == "/api/teach/board":
                if body.get("confirmed") is not True:
                    raise ValueError("请先确认板上插补路径净空。")
                self.bridge.submit("replay", speed=.5, firmware=True)
                self._json({"ok": True})
            elif path == "/api/teach/replay":
                if body.get("confirmed") is not True:
                    raise ValueError("请先确认空载、全程净空、手已移开且可随时断电")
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
            elif path == "/api/endpoint-check":
                self._json(self.endpoint_check.handle(self.bridge, self.vision, body))
            elif path.startswith("/api/vision/"):
                self._vision_post(path.removeprefix("/api/vision/"), body)
            else:
                self._json({"ok": False, "error": "未知接口"}, status=404)
        except (ImportError, KeyError, RuntimeError, TypeError, ValueError) as error:
            self._json({"ok": False, "error": str(error)}, status=400)

    def _vlm_scene(self, snapshot):
        """Compact, read-only description of what the VLM may choose from."""
        import cv2
        import numpy as np

        scene = {"blocks": {}, "area": {}, "routes": list(snapshot.get("cells") or []),
                 "state": {"busy": bool(snapshot.get("busy")),
                           "teaching": bool(self.state.teaching),
                           "playing": bool(self.state.playing)}}
        with self.vision.lock:
            board = self.vision.board
            sparse = self.vision.sparse
            if board is None:
                scene["area"] = {"confirmed": False}
                return scene
            target = snapshot.get("target")
            target_color = snapshot.get("color")
            stable = bool(snapshot.get("stable"))
            for color, boxes in (snapshot.get("boxes") or {}).items():
                cubes = []
                for x, y, w, h in boxes:
                    u, v = x + w / 2.0, y + h / 2.0
                    cell = board.cell_at(u, v)
                    grid = cv2.perspectiveTransform(
                        np.float64([[[u, v]]]), board.image_to_grid)[0, 0]
                    margin = sparse.area_margin(grid)
                    cubes.append({
                        "cell": cell,
                        "in_area": margin is not None and margin >= vlm_agent.AREA_MARGIN,
                        "stable": stable if (target and target.get("cell") == cell
                                             and color == target_color) else None,
                    })
                scene["blocks"][color] = {"count": len(boxes), "cubes": cubes}
            scene["area"] = {"cells": list(sparse.points),
                             "confirmed": bool(sparse.confirmed_at),
                             "columns": board.columns, "rows": board.rows}
            jaw = self.state.pulses.get(5)
            jaw_cfg = self.state.settings.get("jaw", {})
            if jaw is not None and jaw_cfg:
                if jaw >= int(jaw_cfg.get("closed", 2500)) - 20:
                    scene["state"]["jaw"] = "闭合"
                elif jaw <= int(jaw_cfg.get("open", 500)) + 20:
                    scene["state"]["jaw"] = "张开"
                else:
                    scene["state"]["jaw"] = "半开"
        return scene

    def _vision_post(self, action, body):
        if action == "board":
            self.vision.register(body["columns"], body["rows"], body.get("pixels"))
        elif action in ("camera", "color"):
            with self.vision.lock:
                if self.vision.busy:
                    raise ValueError("请先结束当前视觉任务。")
                if action == "color":
                    self.vision.select_color(body["color"])
                elif body.get("enabled") is False:
                    self.vision.stop()
                else:
                    idx = body.get("index")
                    if idx is not None and (type(idx) is not int or not 0 <= idx <= 20):
                        raise ValueError("相机编号须为 0–20，或选择得力自动识别。")
                    self.vision.start(idx)
        elif action == "teach":
            cell = body["cell"]
            if type(cell) is not str or body.get("confirmed") is not True:
                raise ValueError("请在界面确认操作。")
            with self.vision.lock:
                if self.vision.busy:
                    raise ValueError("请先结束当前视觉任务。")
                self.vision.key(cell)
                self.vision.set_task("等待串口处理…", True)
                self.bridge.submit("vision_teach", cell=cell)
        elif action == "vlm":
            instruction = body.get("instruction")
            if not isinstance(instruction, str) or not instruction.strip():
                raise ValueError("请输入指令。")
            instruction = instruction.strip()
            if len(instruction) > 200:
                raise ValueError("指令太长（最多 200 字）。")
            if self.state.teaching or self.state.playing:
                raise ValueError("请先锁定姿态或结束复现，再让 VLM 理解指令。")
            if self.vision.busy:
                raise ValueError("请先结束当前视觉任务。")
            snapshot = self.vision.snapshot()
            if snapshot.get("frame") is None:
                raise ValueError("请先打开相机。")
            with self.vision.lock:
                image = self.vision.fresh_frame()[2]
            scene = self._vlm_scene(snapshot)
            proposal = vlm_agent.propose(instruction, scene, image)
            self._json({"ok": True, "proposal": proposal, "vlm": vlm_agent.status()})
            return
        elif action == "mark-pick":
            self.vision.mark_pick()
        elif action == "reuse-placement":
            with self.vision.lock:
                if body.get("confirmed") is not True or self.vision.busy or not self.vision.can_reuse():
                    raise ValueError("无法核对上次保存的四点，请重新采点。")
                self.vision.placement_ok=True
                self.vision.clear_hover()
                self.vision.set_task("已确认棋盘与底座相对位置不变，请重新定位。")
        elif action == "simulate":
            if self.state.teaching or self.state.playing:
                raise ValueError("请先结束示教或回放。")
            self.vision.play_sim(body.get("plan_id"))
        elif action == "route-preview":
            if not isinstance(body.get("cell"), str):
                raise ValueError("请先选择目标格。")
            if self.state.teaching or self.state.playing:
                raise ValueError("请先锁定姿态或结束复现，再定位预览。")
            preview = self.vision.preview_route(body["cell"], body.get("template"))
            self._json({"ok": True, "preview": preview})
            return
        elif action == "reset-home":
            if body.get("confirmed") is not True:
                raise ValueError("请确认复位路径有净空。")
            with self.vision.lock:
                if self.vision.busy or self.state.teaching or self.state.playing:
                    raise ValueError("请先结束示教或当前任务，再复位。")
                self.vision.set_task("正在准备复位并读取六轴…", True)
                self.bridge.submit("vision_home")
        elif action in ("sparse-anchor", "route-hover", "route-pick"):
            if body.get("confirmed") is not True or not isinstance(body.get("cell"), str):
                raise ValueError("请在界面确认操作。")
            with self.vision.lock:
                if self.vision.busy:
                    raise ValueError("请先结束当前视觉任务。")
                cell = body["cell"]
                self.vision.key(cell)
                if action == "sparse-anchor":
                    self.vision.set_anchor_result(cell, "pending", f"正在读取 {cell}，请扶稳。")
                    self.vision.set_task(f"正在读取 {cell} 的舵机位置…", True)
                else:
                    if action == "route-hover":
                        plan = self.vision.reviewed_plan(cell)
                    else:
                        plan = self.vision.reviewed_route_hover(cell)
                    if body.get("plan_id") != plan["id"]:
                        raise ValueError("定位预览已更新，请重新确认目标。")
                    self.vision.set_task("等待串口处理…", True)
                self.bridge.submit(action.replace("-", "_"), cell=cell)
        elif action == "route-release":
            if body.get("confirmed") is not True:
                raise ValueError("请在界面确认操作。")
            with self.vision.lock:
                if self.vision.busy or self.state.teaching or self.state.playing:
                    raise ValueError("请先结束当前示范或复现，再张开夹爪。")
                self.vision.set_task("等待串口处理…", True)
                self.bridge.submit("route_release")
        elif action == "sparse-save":
            with self.vision.lock:
                if self.vision.busy or self.state.teaching or self.state.playing:
                    raise ValueError("请先结束示教并锁定机械臂，再保存标定。")
                try:
                    self.vision.confirm_placement()
                except OSError as error:
                    raise ValueError(f"写入标定失败：{error}") from error
                self.vision.set_task("四点标定已保存，可以定位预览。")
        elif action == "sparse-clear":
            if body.get("confirmed") is not True:
                raise ValueError("请确认清空标定。")
            with self.vision.lock:
                if self.vision.busy:
                    raise ValueError("请先结束当前视觉任务。")
                try:
                    self.vision.archive(self.vision.sparse.path)
                    self.vision.sparse.clear()
                    self.vision.placement_ok=False
                    self.vision.anchors_here.clear()
                except OSError as error:
                    raise ValueError(f"不能清空标定：{error}") from error
                self.vision.anchor_result = None
                self.vision.clear_hover()
        elif action == "deepseek":
            snapshot = self.vision.snapshot()
            summary = {"dimensions": self.vision.sparse.dimensions,
                       "calibration": {key: snapshot["sparse"][key]
                                       for key in ("cells", "passed", "error", "pitch_error",
                                                   "residuals", "reason")},
                       "target_cell": (snapshot["target"] or {}).get("cell"),
                       "templates": snapshot["cells"]}
            self._json({"ok": True, "advice": deepseek_advice.advise(summary)})
            return
        else:
            self._json({"ok": False, "error": "未知的视觉操作"}, status=404)
            return
        self._json({"ok": True})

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
    parser.add_argument("--deli", action="store_true", help="启动时打开得力相机和视觉工作台")
    parser.add_argument("--offline", action="store_true", help="启动时不连接保存的串口")
    parser.add_argument("--axis-probes", type=Path, help="经人工审核的 E1 探针 JSON，仅普通复现与腕部校正")
    args = parser.parse_args()

    settings = load_settings()
    state = SharedState(settings)
    vision = VisionStation(BASE / "vision_routes.json")
    bridge = Bridge(state, vision)
    if args.axis_probes:
        bridge.calibration = axis_calib.reviewed(json.loads(args.axis_probes.read_text(encoding="utf8")))
        state.add_log("已加载双向探针，仅用于普通复现和 003 有界校正", "warn")
    renderer = Renderer(state, vision)
    Handler.state = state
    Handler.bridge = bridge
    Handler.renderer = renderer
    Handler.vision = vision

    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    server.daemon_threads = True
    # MuJoCo 的 OpenGL 上下文必须在创建它的线程里使用；主线程负责渲染，
    # HTTP 服务和串口各跑一个后台线程。
    threading.Thread(target=server.serve_forever, daemon=True, name="jibot-http").start()
    bridge.start()
    state.add_log("数字孪生服务已启动")
    if args.serial:
        bridge.submit("connect", port=args.serial)
    elif not args.offline and settings.get("port"):
        state.add_log(f"自动连接上次的串口 {settings['port']}")
        bridge.submit("connect", port=settings["port"])
    else:
        state.add_log("选择串口后点击「连接」")

    url = f"http://127.0.0.1:{args.port}/"
    if args.deli:
        vision.start(None)
        url += "#vision"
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
        vision.stop()
        bridge.shutdown()
        # 等串口线程退出：如果正在示教，_close 会先按当前位置重新上锁。
        bridge.join(3.0)
        server.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
