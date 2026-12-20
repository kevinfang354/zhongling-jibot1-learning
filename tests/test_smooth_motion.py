"""平滑连续复现（smooth_motion / stream 档）：离线规划、校验与平台接线，不接触真机。"""
import json
import math
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from unittest.mock import Mock, patch
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer

import numpy as np

BASE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(BASE))
sys.path.insert(0, str(BASE / "tests"))

import hold_guard  # noqa: E402
from jibot import playback  # noqa: E402
import smooth_motion as sm  # noqa: E402
import twin_server  # noqa: E402
from test_native_replay import example  # noqa: E402
from test_twin_teach import make_bridge  # noqa: E402

ROOT = BASE
RECORDING = BASE / "teach_recording.json"


def _frames_by_axis(events):
    lanes = {}
    for due, frames in events:
        for axis, pulse, duration in frames:
            lanes.setdefault(int(axis), []).append((int(due), int(pulse), int(duration)))
    return lanes


class ParamsTests(unittest.TestCase):
    def test_tiers_are_monotonic(self):
        names = ["standard", "degraded", "fragile"]
        params = [sm.params_for(name) for name in names]
        for weaker, stronger in zip(params[1:], params[:-1]):
            self.assertTrue((weaker.v < stronger.v).all())
            self.assertTrue((weaker.a < stronger.a).all())
            self.assertTrue((weaker.j < stronger.j).all())
            self.assertTrue((weaker.deadband > stronger.deadband).all())
            self.assertLess(weaker.dv_max, stronger.dv_max)
            self.assertGreaterEqual(weaker.chunk_min_ms, stronger.chunk_min_ms)
            self.assertGreater(weaker.chunk_max_ms, stronger.chunk_max_ms)
            self.assertGreaterEqual(weaker.path_smooth_p, stronger.path_smooth_p)
        self.assertEqual(params[0].v.tolist(), [200, 320, 320, 280, 300, 220])
        with self.assertRaises(ValueError):
            sm.params_for("unknown")

    def test_load_params_overrides_and_validation(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "smooth_params.json"
            path.write_text(json.dumps({"tier": "degraded", "v_override": 1, "dv_max": 30,
                                        "chunk_min_ms": 150, "deadband": [3, 3, 4, 15, 3, 3]}),
                            encoding="utf-8")
            # 未知键忽略；缺省字段继承档位
            params = sm.load_params(path)
            self.assertEqual(params.tier, "degraded")
            self.assertEqual(params.dv_max, 30.0)
            self.assertEqual(params.chunk_min_ms, 150)
            self.assertEqual(params.deadband.tolist(), [3, 3, 4, 15, 3, 3])
            base = sm.params_for("degraded")
            self.assertTrue(np.allclose(params.v, base.v))
            params = sm.load_params(path, tier="standard")
            self.assertEqual(params.tier, "standard")
            self.assertEqual(params.dv_max, 30.0)
            path.write_text(json.dumps({"v": [1, 2, 3]}), encoding="utf-8")
            with self.assertRaises(ValueError):
                sm.load_params(path)
            path.write_text(json.dumps({"chunk_min_ms": 300, "chunk_max_ms": 200}), encoding="utf-8")
            with self.assertRaises(ValueError):
                sm.load_params(path)
            path.write_text("[]", encoding="utf-8")
            with self.assertRaises(ValueError):
                sm.load_params(path)
            missing = sm.load_params(Path(folder) / "absent.json", tier="fragile")
            self.assertEqual(missing.tier, "fragile")


class SCurveTests(unittest.TestCase):
    def test_phases_bounds(self):
        for L, V, A, J in [(1100, 320, 720, 2880), (260, 270, 677, 2708), (40, 300, 500, 2000),
                           (5, 300, 500, 2000), (3000, 200, 2000, 8000)]:
            phases = sm._scurve_phases(L, V, A, J)
            tt, ss = sm._sample_phases(phases)
            self.assertAlmostEqual(float(ss[0]), 0.0)
            self.assertAlmostEqual(float(ss[-1]), L, places=6)
            self.assertTrue(np.all(np.diff(ss) >= -1e-9))
            self.assertTrue(np.all(np.diff(tt) > 0))
            v = np.diff(ss) / np.diff(tt)
            self.assertLessEqual(float(v.max()), V * 1.01 + 1e-6)
            a = np.diff(v) / np.diff(tt)[:-1]
            self.assertLessEqual(float(np.abs(a).max()), A * 1.05 + 1e-6)
            self.assertLess(float(v[0]), 0.06 * V + 1e-6)
            self.assertLess(float(v[-1]), 0.06 * V + 1e-6)


class CleanTests(unittest.TestCase):
    def recording(self):
        rows = []
        for i in range(0, 7):        # 上升段 0→600 ms
            rows.append([i * 100, [1500, 1500 + i * 30, 1500 - i * 10, 1500, 1500, 1500]])
        for i in range(7, 10):       # 短暂停留 600→900 ms（300 ms，应与前后合并为一段）
            rows.append([i * 100, [1500, 1680, 1440, 1500, 1500, 1500]])
        for i in range(10, 16):      # 下降段 1000→1500 ms
            rows.append([i * 100, [1500, 1800 - (i - 10) * 60, 1440 + (i - 10) * 12, 1500, 1500, 1500]])
        rows.append([1600, [1500, 1500, 1500, 1500, 1500, 1500]])
        rows.append([1700, [1500, 1501, 1500, 1500, 1500, 1500]])   # 1 P 抖动
        rows.append([1800, [1500, 1500, 1500, 1500, 1500, 1500]])
        return rows

    def test_strokes_static_and_micro_moves(self):
        params = sm.params_for("standard")
        t, poses, strokes = sm.clean(self.recording(), params)
        self.assertEqual(len(strokes), 1)
        self.assertEqual(poses[0].tolist(), self.recording()[0][1])
        self.assertEqual(poses[-1].tolist(), self.recording()[-1][1])
        # 尾部 1 P 抖动并入静置段，不改变终态。
        self.assertEqual(poses[-2].tolist(), [1500] * 6)
        # 末端停留保持原姿态。
        self.assertEqual(poses[-4].tolist(), [1500] * 6)

    def test_rejects_bad_input(self):
        with self.assertRaises(ValueError):
            sm.clean([[0, [1500] * 6]])
        with self.assertRaises(ValueError):
            sm.clean([[0, [1500] * 6], [1000, [1500] * 6]])  # 空档 > 900 ms
        with self.assertRaises(ValueError):
            sm.clean([[0, [1500] * 6], [100, [400] * 6]])  # 超出 500–2500


class PlanTests(unittest.TestCase):
    def check_plan(self, recording, tier):
        points, events, info = sm.plan(recording, tier=tier)
        self.assertEqual(info["profile"], "stream")
        self.assertEqual(info["tier"], tier)
        self.assertTrue(events)
        # 事件时间严格递增、同轴严格不重叠、000 单独成帧且 ≥300 ms。
        prev = -1
        lanes = _frames_by_axis(events)
        last = {}
        for due, frames in events:
            self.assertGreaterEqual(due, prev)
            prev = due
            axes = [axis for axis, _, _ in frames]
            self.assertEqual(len(axes), len(set(axes)))
            if 0 in axes:
                self.assertEqual(len(axes), 1)
                self.assertGreaterEqual(frames[0][2], 300)
            for axis, pulse, duration in frames:
                self.assertTrue(500 <= pulse <= 2500)
                self.assertTrue(1 <= duration <= 9999)
                if axis in last:
                    self.assertGreaterEqual(due, last[axis][0] + last[axis][1])
                last[axis] = (due, duration)
        # 末态等于示教末态；采样点终点一致。
        self.assertEqual([int(x) for x in points[-1][1]], [int(x) for x in recording[-1][1]])
        final = {}
        for axis, lane in lanes.items():
            final[axis] = lane[-1][1]
        for axis, pulse in final.items():
            self.assertEqual(pulse, int(recording[-1][1][axis]))
        self.assertEqual(info["duration_ms"], points[-1][0])
        # check_events 重放也通过（含净空检查）。
        sm.check_events([int(x) for x in recording[0][1]], events, sm.params_for(tier))
        return points, events, info

    def test_synthetic_all_tiers(self):
        raw = example()
        durations = []
        for tier in ("standard", "degraded", "fragile"):
            _, events, info = self.check_plan(raw, tier)
            durations.append(info["duration_ms"])
            self.assertGreaterEqual(info["chunks"], 1)
            self.assertTrue(all(60 <= f <= sm.params_for(tier).chunk_max_ms + sm.BASE_MIN_MS
                                for _, frames in events for _, _, f in frames))
        self.assertLess(durations[0], durations[1])
        self.assertLess(durations[1], durations[2])

    def test_base_leads_nonbase_by_30ms(self):
        rows = []
        for i in range(0, 21):
            ratio = min(i, 10, 20 - i) / 10.0
            rows.append([i * 120, [1500 + round(60 * ratio), 1500 + round(100 * ratio),
                                   1500 - round(40 * ratio), 1500, 1500, 1500]])
        _, events, _ = self.check_plan(rows, "standard")
        lanes = _frames_by_axis(events)
        self.assertIn(0, lanes)
        dues = {due for due, _ in events}
        for due, _, duration in lanes[0]:
            self.assertGreaterEqual(duration, 300)
            self.assertIn(due + 30, dues)
            self.assertTrue(any(0 not in [a for a, _, _ in frames]
                                for d, frames in events if d == due + 30))

    def test_real_recording_all_tiers_and_faster_than_native(self):
        if not RECORDING.is_file():
            self.skipTest("no teach_recording.json")
        raw = json.loads(RECORDING.read_text(encoding="utf-8"))["points"]
        durations = {}
        for tier in ("standard", "degraded", "fragile"):
            points, events, info = self.check_plan(raw, tier)
            durations[tier] = info["duration_ms"]
            self.assertEqual(info["params"]["tier"], tier)
        self.assertLess(durations["standard"], durations["degraded"])
        self.assertLess(durations["degraded"], durations["fragile"])
        native_pts, _, native_info = playback.plan(raw, "native")
        self.assertLess(durations["standard"], native_info["duration_ms"])
        # 平滑参数档变弱时分块更长、死区更大：指令数不减。
        self.assertGreaterEqual(sum(sm.params_for("fragile").deadband),
                                sum(sm.params_for("standard").deadband))

    def test_check_events_rejects_bad_sequences(self):
        start = [1500] * 6
        ok = [(0, ((1, 1500, 300),))]
        with self.assertRaises(ValueError):
            sm.check_events(start, [(0, ((1, 1500, 200),)), (100, ((1, 1501, 200),))])
        with self.assertRaises(ValueError):
            sm.check_events(start, [(0, ((0, 1500, 300), (1, 1500, 300)))])
        with self.assertRaises(ValueError):
            sm.check_events(start, [(0, ((1, 1500, 300), (1, 1500, 300)))])
        with self.assertRaises(ValueError):
            sm.check_events(start, [(100, ((1, 1500, 300),)), (50, ((2, 1500, 300),))])
        with self.assertRaises(ValueError):
            sm.check_events(start, [(0, ((1, 400, 300),))])
        with self.assertRaises(ValueError):
            sm.check_events(start, [(0, ((1, 1500, 0),))])
        with self.assertRaises(ValueError):
            sm.check_events(start, [(0, ((1, 1500, 300),)), (299, ((1, 1501, 300),))])
        self.assertIsNone(sm.check_events(start, ok))
        self.assertIsNone(sm.check_events(start, [(0, ((1, 1500, 300),)), (300, ((1, 1501, 300),))]))
        with patch.object(hold_guard, "FLOOR_GUARD", True):
            with self.assertRaises(ValueError):
                sm.check_events(start, [(0, ((0, 1500, 300),)),
                                        (30, ((1, 1261, 2000), (2, 2186, 2000), (3, 1367, 2000)))])

    def test_endpoint_fix_rules(self):
        cfg = sm.params_dict(sm.params_for("standard"))
        target = [1500, 2200, 1600, 840, 1500, 1230]
        measured = [1495, 2184, 1627, 845, 1505, 1200]
        fix = sm.endpoint_fix(measured, target, cfg)
        self.assertIsNotNone(fix)
        axes = {a: (p, d) for a, p, d in fix}
        self.assertEqual(set(axes), {0, 1, 2, 4})        # 003 腕、005 夹爪不自动补发
        self.assertEqual(axes[0][0], 1505)                # 反向超调：target + error
        self.assertEqual(axes[1][0], 2232)                # 001 肩档位默认超调 2.0：2200 + 16×2
        self.assertEqual(sm.params_for("standard").fix_by_axis, {"001": {"fix_overdrive": 2.0}})
        for tier in sm.TIERS:
            self.assertEqual(sm.params_for(tier).fix_by_axis, {"001": {"fix_overdrive": 2.0}})
        self.assertEqual(axes[2][0], 1573)
        self.assertEqual(axes[4][0], 1495)
        for axis, (_, duration) in axes.items():
            self.assertTrue(180 <= duration <= 600)
        self.assertEqual(axes[2][1], 324)                 # |error|×12 ms
        self.assertIsNone(sm.endpoint_fix(target, target, cfg))
        self.assertIsNone(sm.endpoint_fix([1500, 2200, 1700, 840, 1500, 1200], target, cfg))  # > fix_max_p
        cfg2 = dict(cfg, fix_tol_p=0.0, fix_max_p=1.0)
        self.assertIsNone(sm.endpoint_fix(measured, target, cfg2))
        self.assertEqual(sm.params_for("standard").fix_rounds, 2)
        self.assertGreaterEqual(sm.params_for("degraded").fix_rounds, sm.params_for("standard").fix_rounds)

    def test_fix_overrides(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "params.json"
            overrides = {"001": {"fix_overdrive": 1.5, "fix_rounds": 3,
                                 "fix_tol_p": 6, "fix_max_p": 20}}
            path.write_text(json.dumps(dict(fix_by_axis=overrides)))
            cfg = sm.params_dict(sm.load_params(path))
            path.write_text(json.dumps(cfg))
            self.assertEqual(sm.params_dict(sm.load_params(path)), cfg)
            target = [1500]*6
            measured = [1500, 1484, 1520, 1400, 1500, 1400]
            self.assertEqual(sm.endpoint_fix(measured, target, cfg, round_index=2), [(1, 1524, 192)])
            self.assertIsNone(sm.endpoint_fix(measured, target, cfg, round_index=3))
            measured[1] = 1479
            self.assertIsNone(sm.endpoint_fix(measured, target, cfg))
            # 逐轴缺项继承档位默认（001 超调 2.0）或文件顶层标量，显式逐轴值优先
            only_shoulder = [1500, 1484, 1500, 1500, 1500, 1500]
            path.write_text(json.dumps(dict(fix_by_axis={"001": {"fix_rounds": 3}})))
            self.assertEqual(sm.endpoint_fix(only_shoulder, target, sm.params_dict(sm.load_params(path))), [(1, 1532, 192)])
            path.write_text(json.dumps(dict(fix_overdrive=1.5)))
            self.assertEqual(sm.endpoint_fix(only_shoulder, target, sm.params_dict(sm.load_params(path))), [(1, 1524, 192)])
            path.write_text(json.dumps(dict(fix_overdrive=1.5, fix_by_axis={"001": {"fix_overdrive": 2.5}})))
            self.assertEqual(sm.endpoint_fix(only_shoulder, target, sm.params_dict(sm.load_params(path))), [(1, 1540, 192)])
            for bad in [{"003": {}}, {"005": {}}, {"001": {"fix_rounds": 0.5}},
                        {"001": {"fix_max_p": float("nan")}}, {"001": {"typo": 1}},
                        {"001": {"fix_overdrive": -1}}, {"001": None}]:
                path.write_text(json.dumps(dict(fix_by_axis=bad)))
                with self.assertRaises(ValueError):
                    sm.load_params(path)

    def test_playback_stream_profile(self):
        raw = example()
        points, events, info = playback.plan(raw, "stream", tier="degraded")
        self.assertEqual(info["profile"], "stream")
        self.assertEqual(info["tier"], "degraded")
        self.assertEqual(info["duration_ms"], points[-1][0])
        self.assertTrue(events)
        with self.assertRaises(ValueError):
            playback.plan(raw, "stream", speed=0.5)
        with self.assertRaises(ValueError):
            playback.plan(raw, "stream", calibration={"x": 1})


class ServerTests(unittest.TestCase):
    def fake(self, recording=None):
        b, s = make_bridge(dict.fromkeys(range(6), 1500))
        b.last_recording = recording or example()
        return b, s

    def test_stream_flow_mock_io(self):
        b, s = self.fake()
        events_expected = None
        with patch("twin_server.time.monotonic", return_value=0.0) as now, \
                patch("twin_server.time.sleep"):
            b._start_playback(stream=True, tier="standard")
            self.assertTrue(s.playing)
            self.assertTrue(s.stream_active)
            self.assertEqual(b.playback["tier"], "standard")
            info = b.playback["info"]
            events_log = [event for event in b.playback["events"]]
            # 平滑连续执行期间拒绝其他动作指令，必须显式停止。
            b.submit("move", axis=1, pulse=1600, duration=300)
            b._drain_commands()
            self.assertTrue(any("平滑连续复现中" in row["text"] for row in s.log))
            horizon = info["duration_ms"] + 5000
            for ms in range(0, horizon, 4):
                now.return_value = ms / 1000.0
                b._poll_cycle()
                if not s.playing:
                    break
            events_expected = info["events"]
            self.assertFalse(s.playing)
            self.assertFalse(s.stream_active)
            self.assertIn("示教复现完成", s.last_endpoint)
            targets = [row for row in s.native_trace if row[1] == "target"]
            self.assertGreaterEqual(len(targets), events_expected)
            per_event = {}
            for due, frames in events_log:
                per_event[due] = per_event.get(due, 0) + len(frames)
            self.assertEqual(len(targets), sum(per_event.values()))
            self.assertTrue(any(row[1] == "read" for row in s.native_trace))
            self.assertFalse(any(f.startswith(b"$IPG") for f in b.device.frames))
            self.assertTrue(all(not f.startswith(b"{") or b"#000" not in f
                                for f in b.device.written))
            # 执行中下发的 move 没有到达串口。
            self.assertFalse(any(f == b"#001P1600T0300!" for f in b.device.frames))

    def test_base_outlier_only_repeats_base(self):
        b, s = self.fake()
        original = b._read_base

        def read():
            value = original()
            if b.playback["phase"] == "finish" and len(b.playback["checks"]) == 1:
                return value - 125
            return value

        with patch("twin_server.time.monotonic", return_value=0.0) as now, patch(
                "twin_server.time.sleep"), patch.object(b, "_read_base", read):
            b._start_playback(stream=True, tier="standard")
            for ms in range(0, 20000, 4):
                now.return_value = ms / 1000
                b._poll_cycle()
                if not s.playing:
                    break
        self.assertIn("示教复现完成", s.last_endpoint)
        self.assertIn("000=+0", s.last_endpoint)
        messages = [row["text"] for row in s.log]
        self.assertFalse(any("终点闭环补发" in m for m in messages))
        self.assertEqual([m for m in messages if "追加回读" in m],
                         ["终点追加回读 000 共 3 次，最终极差 125 P，中位 1500 P"])
        axes = [r[2] for r in s.native_trace if r[1] == "endpoint"]
        self.assertEqual(axes, list(range(6))*3 + [0]*3)

    def test_endpoint_fix_rounds_on_stuck_axis(self):
        b, s = self.fake()
        b.device.move_offset[2] = 20       # 模拟肘轴总是高 20 P（超出容差 18 P）：超调补发后落回目标
        with patch("twin_server.time.monotonic", return_value=0.0) as now, \
                patch("twin_server.time.sleep"):
            b._start_playback(stream=True, tier="standard")
            horizon = b.playback["info"]["duration_ms"] + 14000
            for ms in range(0, horizon, 4):
                now.return_value = ms / 1000.0
                b._poll_cycle()
                if not s.playing:
                    break
            self.assertFalse(s.playing)
            fixes = [row["text"] for row in s.log if "终点闭环补发" in row["text"]]
            self.assertEqual(len(fixes), 1)
            self.assertIn("002=+20", fixes[0])
            self.assertIn("002→1480/240ms", fixes[0])
            self.assertIn("示教复现完成", s.last_endpoint)
            self.assertIn("002=+0", s.last_endpoint)
            self.assertIn(b"#002P1480T0240!", b.device.frames)

    def test_endpoint_fix_skipped_within_tolerance(self):
        b, s = self.fake()
        b.device.move_offset[2] = 10       # 误差 10 P 在终点容差 18 P 内：不补发
        with patch("twin_server.time.monotonic", return_value=0.0) as now, \
                patch("twin_server.time.sleep"):
            b._start_playback(stream=True, tier="standard")
            horizon = b.playback["info"]["duration_ms"] + 12000
            for ms in range(0, horizon, 4):
                now.return_value = ms / 1000.0
                b._poll_cycle()
                if not s.playing:
                    break
            self.assertFalse(s.playing)
            self.assertFalse(any("终点闭环补发" in row["text"] for row in s.log))
            self.assertIn("示教复现完成", s.last_endpoint)
            self.assertIn("002=+10", s.last_endpoint)

    def test_stream_stop_and_late(self):
        for mode in ("stop", "late", "loss"):
            b, s = self.fake()
            with patch("twin_server.time.monotonic", return_value=0.0):
                b._start_playback(stream=True, tier="standard")
            if mode == "stop":
                b._cancel_playback("用户停止")
            elif mode == "late":
                pb = b.playback
                pb.update(phase="stream", epoch=0.0, quiet=0.0, sent=0, axis_miss=[0] * 6)
                b._native_tick(pb, 2.0)
            else:
                pb = b.playback
                pb.update(phase="stream", epoch=0.0, quiet=0.0, sent=0, axis_miss=[0] * 6)
                b._read_axis = lambda *a: None
                for _ in range(3):
                    b._native_tick(pb, 0.0)
            self.assertFalse(s.playing)
            self.assertFalse(s.stream_active)
            self.assertEqual(b.device.frames, [b"$DST!"])
            self.assertIn("未取得", s.last_endpoint)
        # 互斥：stream 不能与板上/长段同开。
        b, s = self.fake()
        b._probe_ip = lambda: 2
        b._start_playback(stream=True, native=True)
        self.assertFalse(s.playing)
        self.assertIn("互斥", s.log[-1]["text"])


class RouteTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.state = twin_server.SharedState(twin_server.default_settings())
        cls.bridge = Mock()
        cls.bridge.last_recording = example()
        cls.old_state, cls.old_bridge = twin_server.Handler.state, twin_server.Handler.bridge
        twin_server.Handler.state = cls.state
        twin_server.Handler.bridge = cls.bridge
        cls.server = ThreadingHTTPServer(("127.0.0.1", 0), twin_server.Handler)
        cls.thread = threading.Thread(target=cls.server.serve_forever, daemon=True)
        cls.thread.start()
        cls.base = f"http://127.0.0.1:{cls.server.server_port}"

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.server.server_close()
        twin_server.Handler.state, twin_server.Handler.bridge = cls.old_state, cls.old_bridge

    def setUp(self):
        self.bridge.submit.reset_mock()

    def post(self, path, payload):
        request = urllib.request.Request(self.base + path, data=json.dumps(payload).encode("utf-8"),
                                         headers={"Content-Type": "application/json"}, method="POST")
        try:
            with urllib.request.urlopen(request) as resp:
                return resp.status, json.loads(resp.read().decode("utf-8"))
        except urllib.error.HTTPError as error:
            return error.code, json.loads(error.read().decode("utf-8"))

    def test_stream_route_requires_confirmation_and_submits_tier(self):
        status, body = self.post("/api/teach/stream", {"tier": "standard"})
        self.assertEqual(status, 400)
        self.assertIn("确认", body["error"])
        self.bridge.submit.assert_not_called()
        status, body = self.post("/api/teach/stream", {"confirmed": True, "tier": "bogus"})
        self.assertEqual(status, 400)
        self.bridge.submit.assert_not_called()
        status, body = self.post("/api/teach/stream", {"confirmed": True, "tier": "degraded"})
        self.assertEqual(status, 200)
        self.assertTrue(body["ok"])
        self.bridge.submit.assert_called_once_with("replay", speed=1.0, stream=True, tier="degraded")
        status, body = self.post("/api/teach/stream", {"confirmed": True})
        self.assertEqual(status, 200)
        self.assertEqual(self.bridge.submit.call_args.kwargs["tier"], "standard")

    def test_smooth_preview_and_state(self):
        with urllib.request.urlopen(self.base + "/api/smooth?tier=degraded") as resp:
            info = json.loads(resp.read().decode("utf-8"))
        self.assertTrue(info["ok"])
        self.assertEqual(info["profile"], "stream")
        self.assertEqual(info["tier"], "degraded")
        self.assertGreater(info["duration_ms"], 0)
        with self.assertRaises(urllib.error.HTTPError) as ctx:
            urllib.request.urlopen(self.base + "/api/smooth?tier=bogus")
        self.assertEqual(ctx.exception.code, 400)
        snap = self.state.snapshot()
        self.assertTrue(snap["stream_profile"])
        self.assertFalse(snap["stream_active"])
        self.assertEqual(snap["stream_tiers"], ["standard", "degraded", "fragile"])


class FrontendContract(unittest.TestCase):
    def test_stream_ui_wiring(self):
        html = (ROOT / "twin_ui" / "index.html").read_text(encoding="utf-8")
        js = (ROOT / "twin_ui" / "app.js").read_text(encoding="utf-8")
        self.assertIn('value="stream"', html)
        self.assertIn('id="streamTier"', html)
        for tier in ("standard", "degraded", "fragile"):
            self.assertIn(f'value="{tier}"', html)
        self.assertIn('mode.value === "stream"', js)
        self.assertIn("/api/teach/stream", js)
        self.assertIn('stream_profile', js)
        self.assertIn("平滑复现", js)


if __name__ == "__main__":
    unittest.main()
