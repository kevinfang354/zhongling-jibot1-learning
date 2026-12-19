"""synthetic 假链路隔离验收，不打开设备。"""
import json
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from experiments.binding import record_run
from experiments.validate_run import validate
from jibot.config import DEFAULT_POSE, default_settings
import live_execute
from test_twin_teach import FakeSerial
import test_endpoint_check
from twin_server import Bridge, SharedState


class Link(FakeSerial):
    def open(self, port):
        assert port == "synthetic"

    clear = FakeSerial.reset_input_buffer

    def events(self):
        return self.read(self.in_waiting).splitlines()

    def write(self, frame):
        n = super().write(frame)
        if frame == b"$GETA!":
            self.rx = b"AAA"
        elif b"T" in frame and frame.startswith(b"#"):
            self.rx = frame
        return n


def arm(tap=None):
    bridge = Bridge(SharedState(default_settings()), tap=tap)
    bridge.device = FakeSerial(enumerate(DEFAULT_POSE))
    return bridge


def data(tap, name="summary.json"):
    return json.loads((tap.run.path/name).read_text("utf8"))


class Binding(unittest.TestCase):
    def start(self, clock=None, exp="E1", **extra):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        tags = dict(synthetic=True, batch="synthetic", condition="synthetic",
                    direction=-1, sweep=1, start_p=2200, **extra)
        with patch("subprocess.check_output", side_effect=["a"*40, ""]):
            return record_run(exp, "@IPV2!", default_settings(), [[0, list(DEFAULT_POSE)]],
                              tags, folder.name, clock=clock)

    def test_bridge_complete(self):
        with self.start(iter([0, 800, 900, 1000]).__next__) as tap:
            b = arm(tap)
            b._send(b"#002P2190T0400!")
            b.playback = dict(phase="finish")
            for _ in range(3):
                b._read_axis(2)
            self.assertEqual(tap.finish(ok=True, estop=False, safety_ok=True, hold_ok=True,
                                        limits_ok=True, no_extrapolation=True), [])
        self.assertEqual(data(tap)["endpoint_reads"][2], [2190]*3)
        self.assertEqual(data(tap)["event_count"], 4)

    def test_exact_wire_and_stop(self):
        def drive(b):
            with patch("twin_server.time.sleep") as sleep:
                b._send_pose_group({0: 1508, 1: 2200, 3: 850}, 400)
                b._read_base()
                b._stop()
                return b.device.written, sleep.call_args_list
        with self.start() as tap:
            observed = drive(arm(tap))
            self.assertEqual(observed, drive(arm()))
            self.assertEqual(observed[0], [b"#000P1508T0300!", b"{#001P2200T0400!#003P0850T0400!}",
                                           b"$BUS:000!", b"$DST!"])
            self.assertTrue(tap.finish(estop=True, safety_ok=False, ok=True))
        self.assertEqual(data(tap)["status"], "failed")
        self.assertTrue(data(tap)["estop"])
        self.assertIn("DST", data(tap)["reason"])

    def test_timeout_and_unconfirmed(self):
        with self.start() as tap:
            b = arm(tap)
            with patch.object(b, "_read_until", return_value=b""):
                b._read_axis(2)
            self.assertTrue(tap.finish(ok=True, estop=False, safety_ok=None))
        self.assertIsNone(data(tap, "trace.jsonl")["p"])
        self.assertIn("超时", data(tap, "trace.jsonl")["reason"])
        self.assertEqual(data(tap)["status"], "failed")

    def test_abort_or_no_finish(self):
        for crash in (False, True):
            try:
                with self.start() as tap:
                    tap.read(2, 2200)
                    if crash:
                        raise RuntimeError("synthetic")
            except RuntimeError:
                self.assertTrue(crash)
            self.assertEqual(data(tap)["status"], "aborted")
            self.assertIsNone(data(tap)["safety_ok"])
            self.assertIn("status", str(validate(tap.run.path)))

    def test_jog_and_execute(self):
        def drive(jog, tap=None):
            link = Link(enumerate(DEFAULT_POSE))
            seen = []
            if jog:
                session = live_execute.JogLink(link, on_result=lambda *a: seen.append(a[0]))
            else:
                step = live_execute.Step("synthetic", b"#005P1500T0200!", 200, frozenset([5]), pulse=1500)
                session = live_execute.ExecuteSession(link, [step], on_finish=lambda msg, ok: seen.append(ok))
            if tap:
                tap.bind(session)
            (session.connect if jog else session.start)("synthetic", 0)
            moved = False
            for i in range(200):
                session.tick(i/20)
                if seen:
                    break
                if jog and session.ready and not moved:
                    moved = session.move(2, -10, 400, i/20)
            self.assertEqual(seen, [True])
            return link.written
        for jog in (True, False):
            with self.start() as tap:
                self.assertEqual(drive(jog), drive(jog, tap))
                self.assertTrue(tap.result)
                self.assertTrue(tap.finish(estop=False, safety_ok=True))
                self.assertGreater(data(tap)["event_count"], 3)

    def test_preview(self):
        case = test_endpoint_check.EndpointTests()
        case.setUp()
        with self.start(exp="E3", group="preview", pair="synthetic", stall_rule="synthetic") as tap:
            tap.sent(b"#002P2200T0400!")
            for j, pulse in enumerate(DEFAULT_POSE):
                for _ in range(3):
                    tap.read(j, pulse, endpoint=True)
            result = tap.compare(case.ref, case.now, case.b, case.s, True)
            self.assertTrue(result["preview"])
            self.assertEqual(tap.finish(estop=False, safety_ok=True, ok=True, settled=True,
                                        calibration_ok=True, no_visual_move=True, stall_ms=0,
                                        nominal_p=DEFAULT_POSE, command_p=DEFAULT_POSE), [])
            self.assertEqual(data(tap, "vision.json")["vision_xy_mm"], result["vision_xy"])
