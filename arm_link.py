"""Jibot1 serial link and a hardware-free emulator that speaks the same protocol.

Protocol facts taken from the existing project (jibot1_vision.ArmLink, pick_sequence,
position_reader):
  $GETA!            -> AAA                      handshake
  #000PRAD!         -> #000P1500!               position read, 500-2500
                       @PRAD_FAILED:000!        read failure
  #000P1500T0500!   -> same frame echoed        one servo, T in ms
  {#000P..!#001P..!}-> each frame echoed        group move
  $KMS:x,y,z,T!     -> #000P..! … #003P..!      firmware inverse kinematics for 000-003,
                       or @KMS_UNREACHABLE!     each joint frame echoed with the same T
  $DST!             -> #255PDST!                stop
  @TRAJ_BUSY!, @KMS_INVALID!, @KMS_UNREACHABLE!, @GroupMissing!, Jibot1 HAL ready
"""

import heapq
import re
import time

import serial

import jibot_lab  # noqa: F401  (puts LAB on sys.path)
from pick_sequence import firmware_joint_pulses

TOKENS = re.compile(
    rb"AAA|Jibot1 HAL ready|@TRAJ_BUSY!|@KMS_INVALID!|@KMS_UNREACHABLE!|@GroupDone!|@GroupMissing!"
    rb"|#255PDST!|#[0-9]{3}P[0-9]{4}T[0-9]{4}!"
    rb"|#[0-9]{3}P[0-9]{4}!|@000P-P[0-9]{4}!|@PRAD_FAILED:[0-9]{3}!|@BUS_BUSY!")
MOTION_FRAME = re.compile(rb"#([0-9]{3})P([0-9]{4})T([0-9]{4})!")
READ_FRAME = re.compile(rb"#([0-9]{3})PRAD!")
BUS_FRAME = re.compile(rb"\$BUS:([0-9]{3})!")
KMS_FRAME = re.compile(rb"\$KMS:(-?[0-9]{1,4}),(-?[0-9]{1,4}),(-?[0-9]{1,4}),([0-9]{1,4})!")
AXIS_COUNT = 6


class SerialLink:
    """Minimal copy of the project's ArmLink, so this tool does not import the GUI module."""

    def __init__(self):
        self.device = None
        self.pending = b""
        self.on_serial = None

    def open(self, port):
        self.close()
        device = serial.Serial(port=None, baudrate=115200, timeout=0, write_timeout=0.25)
        device.dtr = False
        device.rts = False
        device.port = port
        device.open()
        self.device = device
        self.clear()

    def clear(self):
        self.pending = b""
        self.device.reset_input_buffer()

    def write(self, command):
        if self.device is None:
            raise serial.SerialException("串口未连接")
        if self.device.write(command) != len(command):
            raise serial.SerialTimeoutException("串口未完整发送指令")
        if self.on_serial is not None:
            self.on_serial("tx", command, time.monotonic())

    def events(self):
        if self.device is None:
            return []
        self.pending += self.device.read(min(self.device.in_waiting, 2048))
        matches = list(TOKENS.finditer(self.pending))
        if matches:
            self.pending = self.pending[matches[-1].end():]
        self.pending = self.pending[-160:]
        frames = [match.group() for match in matches]
        if self.on_serial is not None and frames:
            timestamp = time.monotonic()
            for frame in frames:
                self.on_serial("rx", frame, timestamp)
        return frames

    def close(self):
        if self.device is not None:
            self.device.close()
            self.device = None
        self.pending = b""


class FakeArm:
    """Emulate the controller well enough to exercise the executor without hardware.

    Each servo follows its commanded pulse over T with a small lag. Faults can be
    injected: silent_axes never answer a read, stalled_axes ignore moves, and
    offset_pulses shifts what a read reports (a standing following error).
    """

    def __init__(self, start_pulses, *, silent_axes=(), stalled_axes=(), offset_pulses=None,
                 alternate_axis000=False, echo=True, lag_s=0.04, reply_delay_s=0.015,
                 echo_delay_s=0.005):
        self.device = None
        self.on_serial = None
        self.start_pulses = {int(axis): int(pulse) for axis, pulse in start_pulses.items()}
        self.silent_axes = frozenset(silent_axes)
        self.stalled_axes = frozenset(stalled_axes)
        self.offset_pulses = {int(axis): int(value) for axis, value in (offset_pulses or {}).items()}
        self.alternate_axis000 = alternate_axis000
        self.echo = echo
        self.lag_s = lag_s
        self.reply_delay_s = reply_delay_s
        self.echo_delay_s = echo_delay_s
        self.commands = []
        self._pulses = {}
        self._motion = {}
        self._queue = []
        self._seq = 0

    # --- link interface -------------------------------------------------
    def open(self, port):
        self.device = self
        self._pulses = dict(self.start_pulses)
        self._motion = {}
        self._queue = []
        self.commands = []

    def clear(self):
        pass

    def close(self):
        self.device = None
        self._queue = []

    def write(self, command):
        if self.device is None:
            raise serial.SerialException("串口未连接")
        self.commands.append(command)
        body = command.strip()
        if body.startswith(b"{") and body.endswith(b"}"):
            body = body[1:-1]
        if body == b"$GETA!":
            self._schedule(b"AAA", 0.05)
            return
        if body == b"$DST!":
            for axis in list(self._motion):
                self._pulses[axis] = round(self.position(axis))
            self._motion.clear()
            self._schedule(b"#255PDST!", 0.02)
            return
        read = READ_FRAME.fullmatch(body)
        if read is not None:
            axis = int(read[1])
            if axis not in self.silent_axes:
                pulse = self.reported(axis)
                if axis == 0 and self.alternate_axis000:
                    frame = f"@000P-P{pulse:04d}!".encode("ascii")
                else:
                    frame = f"#{axis:03d}P{pulse:04d}!".encode("ascii")
                self._schedule(frame, self.reply_delay_s)
            return
        bus = BUS_FRAME.fullmatch(body)
        if bus is not None:
            axis = int(bus[1])
            if axis == 0 and axis not in self.silent_axes:
                # The base answers a position read with @000P-Pxxxx! inside a bus report.
                raw = f"@000P-P{self.reported(0):04d}!".encode("ascii")
                frame = (f"@BUS:000:TX=1:RX={len(raw)}:ERR=00:MS=5:HEX={raw.hex().upper()}!"
                         ).encode("ascii")
                self._schedule(frame, self.reply_delay_s)
            return
        kms = KMS_FRAME.fullmatch(body)
        if kms is not None:
            x, y, z, duration = (int(value) for value in kms.groups())
            pulses = firmware_joint_pulses(x, y, z)
            if pulses is None:
                self._schedule(b"@KMS_UNREACHABLE!", self.reply_delay_s)
                return
            now = time.monotonic()
            for axis, pulse in enumerate(pulses):
                current = self.position(axis)
                target = round(current) if axis in self.stalled_axes else pulse
                self._motion[axis] = (current, target, now, duration / 1000)
                if self.echo:
                    frame = f"#{axis:03d}P{pulse:04d}T{duration:04d}!".encode("ascii")
                    self._schedule(frame, self.echo_delay_s * (axis + 1))
            return
        matches = list(MOTION_FRAME.finditer(body))
        if not matches or b"".join(match[0] for match in matches) != body:
            return
        now = time.monotonic()
        for index, match in enumerate(matches):
            axis, pulse, duration = (int(value) for value in match.groups())
            if not 0 <= axis < AXIS_COUNT or not 500 <= pulse <= 2500 or not 20 <= duration <= 9999:
                continue
            current = self.position(axis)
            target = round(current) if axis in self.stalled_axes else pulse
            self._motion[axis] = (current, target, now, duration / 1000)
            if self.echo:
                self._schedule(match[0], self.echo_delay_s * (index + 1))

    def events(self):
        if self.device is None:
            return []
        now = time.monotonic()
        frames = []
        while self._queue and self._queue[0][0] <= now:
            frames.append(heapq.heappop(self._queue)[2])
        return frames

    # --- servo model ----------------------------------------------------
    def position(self, axis):
        """Where the servo actually is right now, as a float pulse."""
        now = time.monotonic()
        start, target, began, duration = self._motion.get(
            axis, (self._pulses[axis], self._pulses[axis], now, 0.0))
        if duration <= 0:
            return float(target)
        u = min(1.0, max(0.0, (now - began - self.lag_s) / duration))
        u = u * u * (3 - 2 * u)
        return start + (target - start) * u

    def reported(self, axis):
        """What a position read returns."""
        pulse = round(self.position(axis)) + self.offset_pulses.get(axis, 0)
        return min(2500, max(500, pulse))

    def inject(self, frame, delay=0.0):
        """Queue an unsolicited frame such as Jibot1 HAL ready."""
        self._schedule(frame, delay)

    def nudge(self, axis, delta):
        """Displace a servo as if something pushed it from outside."""
        self._pulses[axis] = min(2500, max(500, round(self.position(axis)) + delta))
        self._motion.pop(axis, None)

    def _schedule(self, frame, delay):
        self._seq += 1
        heapq.heappush(self._queue, (time.monotonic() + delay, self._seq, frame))
