"""拖动示教/锁定逻辑的协议仿真测试（不接触真机）。

Bridge 只用到串口的 write/read/in_waiting/reset_input_buffer/close，
这里用 FakeSerial 模拟控制器：PRAD/位置帧/PULK/$BUS 都有回包。
"""

import re
import shutil
import sys
import time
import unittest
from pathlib import Path

BASE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(BASE))

import twin_server  # noqa: E402

_TEST_DIR = BASE / "tests" / "_tmp_twin"
_ORIG_SETTINGS_FILE = twin_server.SETTINGS_FILE
_ORIG_RECORDING_FILE = twin_server.RECORDING_FILE


def setUpModule():
    _TEST_DIR.mkdir(parents=True, exist_ok=True)
    # 测试不要覆盖真机设置和真实示教记录。
    twin_server.SETTINGS_FILE = _TEST_DIR / "settings.json"
    twin_server.RECORDING_FILE = _TEST_DIR / "recording.json"


def tearDownModule():
    twin_server.SETTINGS_FILE = _ORIG_SETTINGS_FILE
    twin_server.RECORDING_FILE = _ORIG_RECORDING_FILE
    shutil.rmtree(_TEST_DIR, ignore_errors=True)


class FakeSerial:
    def __init__(self, pulses):
        self.pulses = dict(pulses)
        self.rx = b""
        self.written = []    # 原始写入
        self.frames = []     # 拆开 {} 后的单条指令
        self.closed = False
        self.bus_busy = False
        self.move_offset = {}   # 模拟舵机“到不了目标”的固定偏差

    # --- serial.Serial 的最小接口 ----------------------------------------
    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, size):
        chunk, self.rx = self.rx[:size], self.rx[size:]
        return chunk

    def reset_input_buffer(self):
        self.rx = b""

    def write(self, frame):
        self.written.append(frame)
        body = frame.decode("ascii").strip()
        if body.startswith("{") and body.endswith("}"):
            for sub in re.findall(r"#[^!]*!", body[1:-1]):
                self._handle(sub.encode("ascii"))
            return len(frame)
        self._handle(frame)
        return len(frame)

    def _handle(self, frame):
        self.frames.append(frame)
        body = frame.decode("ascii").strip()
        match = re.fullmatch(r"#(\d{3})PRAD!", body)
        if match:
            axis = int(match[1])
            self.rx += f"#{axis:03d}P{self.pulses[axis]:04d}!\r\n".encode("ascii")
            return
        match = re.fullmatch(r"#(\d{3})PULK!", body)
        if match:
            self.rx += body.encode("ascii") + b"\r\n"
            return
        match = re.fullmatch(r"\$BUS:000!", body)
        if match:
            if self.bus_busy:
                self.rx += b"@BUS_BUSY!\r\n"
                return
            raw = f"@000P-P{self.pulses[0]:04d}!".encode("ascii")
            self.rx += (f"@BUS:000:TX=1:RX={len(raw)}:ERR=00:MS=5:"
                        f"HEX={raw.hex().upper()}!\r\n").encode("ascii")
            return
        match = re.fullmatch(r"#(\d{3})P(\d{4})T(\d{4})!", body)
        if match:
            axis = int(match[1])
            self.pulses[axis] = int(match[2]) + self.move_offset.get(axis, 0)
            return
        if body == "$DST!":
            self.rx += b"#255PDST!\r\n"

    def close(self):
        self.closed = True


def make_bridge(pulses):
    state = twin_server.SharedState(twin_server.default_settings())
    state.connected = True
    bridge = twin_server.Bridge(state)
    bridge.device = FakeSerial(pulses)
    return bridge, state


class TeachTests(unittest.TestCase):
    def test_unload_then_lock_at_measured_pose(self):
        bridge, state = make_bridge({0: 1497, 1: 2212, 2: 2203, 3: 831, 4: 1497, 5: 1511})
        bridge._set_teaching(True)
        self.assertTrue(state.teaching)
        pulk = [frame for frame in bridge.device.frames if b"PULK!" in frame]
        self.assertEqual(len(pulk), 6)
        self.assertEqual({int(frame[1:4]) for frame in pulk}, set(range(6)))

        # 用手把肩、肘拖到新位置（仿真里就是回读值变化）
        bridge.device.pulses[1] = 2000
        bridge.device.pulses[2] = 2400
        bridge._set_teaching(False)
        self.assertFalse(state.teaching)
        lock = [frame for frame in bridge.device.frames
                if re.fullmatch(rb"#00[1-5]P\d{4}T0400!", frame)]
        locked = {int(frame[1:4]): int(frame[5:9]) for frame in lock}
        self.assertEqual(len(lock), 5)
        self.assertEqual(locked[1], 2000)
        self.assertEqual(locked[2], 2400)
        self.assertTrue(any(re.fullmatch(rb"#000P\d{4}T\d{4}!", frame)
                            for frame in bridge.device.frames))

    def test_move_is_ignored_while_teaching(self):
        bridge, state = make_bridge({axis: 1500 for axis in range(6)})
        bridge._set_teaching(True)
        before = len(bridge.device.written)
        bridge._move(4, 1600, 600)
        after = bridge.device.written[before:]
        self.assertFalse(any(b"T0600!" in frame for frame in after))
        self.assertEqual(bridge.device.pulses[4], 1500)

    def test_close_relocks_while_teaching(self):
        bridge, state = make_bridge({axis: 1500 for axis in range(6)})
        bridge._set_teaching(True)
        fake = bridge.device
        fake.pulses[2] = 2100
        bridge._close()
        self.assertFalse(state.teaching)
        self.assertTrue(fake.closed)
        lock = [frame for frame in fake.frames
                if re.fullmatch(rb"#\d{3}P\d{4}T0400!", frame)]
        self.assertIn(b"#002P2100T0400!", lock)

    def test_stop_relocks_before_dst(self):
        bridge, state = make_bridge({axis: 1500 for axis in range(6)})
        bridge._set_teaching(True)
        bridge.device.pulses[3] = 900
        bridge._stop()
        self.assertFalse(state.teaching)
        frames = bridge.device.frames
        dst = frames.index(b"$DST!")
        lock = [frame for frame in frames[:dst]
                if re.fullmatch(rb"#00[1-5]P\d{4}T0400!", frame)]
        self.assertEqual(len(lock), 5)
        self.assertIn(b"#003P0900T0400!", lock)
        self.assertTrue(any(re.fullmatch(rb"#000P\d{4}T\d{4}!", frame)
                            for frame in frames[:dst]))


class BaseMotionTests(unittest.TestCase):
    def test_base_motion_model_and_bus_busy(self):
        bridge, state = make_bridge({axis: 1500 for axis in range(6)})
        bridge._move(0, 1520, 200)
        motion = state.base_motion
        self.assertIsNotNone(motion)
        self.assertAlmostEqual(motion["start"], 1500, delta=1)
        self.assertEqual(motion["target"], 1520)
        self.assertGreaterEqual(state.snapshot()["axes"][0]["pulse"], 1500)

        # 底座运动期间总线只回 BUS_BUSY：位置交给轨迹包络，不应标红。
        bridge.device.bus_busy = True
        self.assertIsNone(bridge._read_base())
        self.assertTrue(state.ok[0])
        self.assertIsNotNone(state.base_motion)

        # 运动结束后的一次实测会清掉轨迹，回到实测位置。
        bridge.device.bus_busy = False
        bridge.device.pulses[0] = 1519
        time.sleep(0.30)
        self.assertEqual(bridge._read_base(), 1519)
        self.assertIsNone(state.base_motion)

    def test_home_also_models_base(self):
        bridge, state = make_bridge({axis: 1600 for axis in range(6)})
        bridge._home()
        motion = state.base_motion
        self.assertIsNotNone(motion)
        self.assertEqual(motion["target"], twin_server.DEFAULT_POSE[0])
        self.assertGreaterEqual(motion["end"] - motion["begin"], 2.0)


class ClosedLoopTests(unittest.TestCase):
    def test_gripper_offset_is_compensated(self):
        bridge, state = make_bridge({axis: 1500 for axis in range(6)})
        bridge.device.move_offset[5] = -28
        bridge._move(5, 1480, 20)
        self.assertEqual(bridge.device.pulses[5], 1452)

        time.sleep(0.25)
        bridge._service_corrections()
        self.assertTrue(any(b"#005P1508T" in frame for frame in bridge.device.written))
        self.assertEqual(bridge.device.pulses[5], 1480)

        time.sleep(0.60)
        bridge._service_corrections()
        self.assertNotIn(5, bridge.corrections)
        self.assertEqual(bridge.device.pulses[5], 1480)

    def test_closed_loop_can_be_disabled(self):
        bridge, state = make_bridge({axis: 1500 for axis in range(6)})
        state.settings["closed_loop"] = False
        bridge.device.move_offset[5] = -28
        bridge._move(5, 1480, 20)
        self.assertNotIn(5, bridge.corrections)


class HomePoseTests(unittest.TestCase):
    def test_save_home_and_home_group(self):
        bridge, state = make_bridge(
            {0: 1497, 1: 2212, 2: 2203, 3: 831, 4: 1497, 5: 1511})
        bridge._save_home()
        self.assertEqual(
            state.settings["home_pose"], [1497, 2212, 2203, 831, 1497, 1511])

        bridge._home()
        stopped = [frame for frame in bridge.device.frames if b"T2500!" in frame]
        self.assertEqual(len(stopped), 5)
        self.assertIn(b"#001P2212T2500!", stopped)
        self.assertIn(b"#005P1511T2500!", stopped)
        self.assertTrue(any(re.fullmatch(rb"#000P\d{4}T\d{4}!", frame)
                            for frame in bridge.device.frames))


class RecordingTests(unittest.TestCase):
    def test_record_then_replay(self):
        bridge, state = make_bridge({axis: 1500 for axis in range(6)})
        bridge._set_teaching(True)
        self.assertTrue(state.record_active)
        for pulse in (1550, 1600, 1650):
            bridge.device.pulses[1] = pulse
            bridge._read_axis(1)
            time.sleep(0.12)
            bridge._record_sample()
        bridge._set_teaching(False)
        self.assertFalse(state.teaching)
        self.assertTrue(state.has_recording)
        self.assertGreaterEqual(len(bridge.last_recording), 3)
        self.assertIn(1650, [point[1][1] for point in bridge.last_recording])

        bridge._start_playback(1.0)
        self.assertTrue(state.playing)
        playback = bridge.playback
        playback["t0"] = time.monotonic() - 10
        for _ in range(len(playback["points"]) + 2):
            bridge._service_playback()
            time.sleep(0.01)
        time.sleep(0.35)
        bridge._service_playback()
        self.assertFalse(state.playing)
        self.assertFalse(state.teaching)

    def test_stop_cancels_playback(self):
        bridge, state = make_bridge({axis: 1500 for axis in range(6)})
        bridge.last_recording = [
            [0, [1500, 1500, 1500, 1500, 1500, 1500]],
            [120, [1510, 1510, 1510, 1510, 1510, 1510]],
        ]
        bridge._start_playback(1.0)
        self.assertTrue(state.playing)
        bridge._cancel_playback("测试")
        self.assertFalse(state.playing)
        self.assertIn(b"$DST!", bridge.device.frames)


if __name__ == "__main__":
    unittest.main()
