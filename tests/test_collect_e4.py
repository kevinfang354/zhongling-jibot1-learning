"""纯假链路与合成时钟，绝不枚举设备。"""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

from experiments.analysis import common, e4
from experiments.recorder import dump
from experiments.validate_run import validate
from test_e4_measure import annotate
from tools import collect_e4 as c, preflight
from tools.measure_e4 import measure

ANSWERS = ["确认"]*4 + ["否", "是"]


class SyntheticLink:
    def __init__(self, version=2, fault=None, delay=0):
        self.version, self.fault, self.delay = version, fault or {}, delay
        self.ns, self.sent, self.closed = 0, [], False

    def sleep(self, seconds):
        self.ns += round(seconds*10**9)

    def write(self, frame):
        assert frame in preflight.ALLOWED and not self.closed
        self.sent.append(frame)
        return len(frame)

    def read_until(self, *args):
        self.ns += self.delay
        if len(self.sent) in self.fault:
            value = self.fault[len(self.sent)]
            if isinstance(value, BaseException):
                raise value
            return value
        frame = self.sent[-1]
        if frame == b"$IPV!":
            return f"@IPV{self.version}!".encode()
        if frame == preflight.BUS:
            return b"@BUS:000:TX=1:RX=12:ERR=00:MS=5:HEX="+b"@000P-P1500!".hex().encode()+b"!"
        return frame[:4]+b"P1500!"

    def close(self):
        self.closed = True


def capture(base, link, pose="P1", answers=ANSWERS):
    with patch("builtins.input", side_effect=answers), redirect_stdout(io.StringIO()), \
            patch("subprocess.check_output", side_effect=["a"*40, ""]), \
            patch.object(c, "time") as clock, patch("experiments.binding.monotonic_ns", lambda: link.ns), \
            patch("experiments.recorder.monotonic_ns", lambda: link.ns):
        clock.monotonic_ns.side_effect = lambda: link.ns
        clock.sleep.side_effect = link.sleep
        return c.collect("synthetic", pose, "test", "synthetic", "test",
                         opener=lambda _: link, root=base/"runs/E4")


def data(folder, name="summary.json"):
    return json.loads((folder/name).read_bytes())


class Collection(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.base = Path(tmp.name)

    def test_sequences_and_contract_after_side_measurement(self):
        for version in (1, 2):
            link = SyntheticLink(version, delay=1_000_000)
            folder, ok = capture(self.base, link)
            self.assertTrue(ok and link.closed)
            self.assertEqual(len(link.sent), 61)
            self.assertTrue(all(f in preflight.ALLOWED and b"T" not in f for f in link.sent))
            self.assertEqual(link.sent.count(preflight.BUS), 5 if version == 1 else 0)
            self.assertEqual(link.sent.count(b"#000PRAD!"), 5 if version == 2 else 0)
            self.assertEqual([m["elapsed_s"] for m in data(folder)["sample_marks"]], list(e4.TIMES))
            self.assertIsNone(data(folder)["vision"])
            self.assertEqual(validate(folder), ["缺文件 vision.json"])
            dump(folder/"vision.json", measure(annotate(folder)))
            self.assertEqual(validate(folder, "E4"), [])
            run = common.load(folder, "E4")
            self.assertEqual(len(e4.measure(run)), 5)
            self.assertEqual(run.commands, [])
            for s in e4.TIMES:
                for j in e4.AXES:
                    t = [r["t_ms"] for r in run.reads if r["axis"] == j and r["sample_s"] == s]
                    self.assertEqual(len(t), 3)
                    self.assertTrue(all(b-a >= 100 for a, b in zip(t, t[1:])))

    def test_timeout_invalid_and_disconnect(self):
        for bad in (b"", b"#004P1500!", b"#001P2501!", OSError("synthetic")):
            link = SyntheticLink(fault={2: bad})
            folder, ok = capture(self.base, link)
            self.assertFalse(ok)
            self.assertTrue(link.closed and len(link.sent) == 2)
            row = data(folder, "trace.jsonl")
            self.assertIsNone(row["p"])
            self.assertIn("001", row["reason"])
            self.assertEqual(data(folder)["status"], "failed")
            self.assertTrue(validate(folder))

    def test_overrun_spread_version_and_abort(self):
        for link, reason in [(SyntheticLink(delay=100_000_000), "错过"),
                             (SyntheticLink(fault={6: b"#001P1506!"}), "极差"),
                             (SyntheticLink(3), "IPV")]:
            folder, ok = capture(self.base, link)
            self.assertFalse(ok)
            self.assertIn(reason, data(folder)["reason"])
            self.assertTrue(link.closed)
        link = SyntheticLink(fault={3: KeyboardInterrupt()})
        with self.assertRaises(KeyboardInterrupt):
            capture(self.base, link)
        self.assertTrue(link.closed)
        self.assertIn("aborted", [data(f)["status"] for f in (self.base/"runs/E4").iterdir()])

    def test_confirmation_and_args(self):
        opener = Mock()
        for i in range(4):
            with patch("builtins.input", side_effect=["确认"]*i+["否"]), self.assertRaises(ValueError):
                c.collect(*["test"]*5, opener=opener, root=self.base)
        for i in range(5):
            args = ["test"]*5
            args[i] = "  "
            self.assertRaises(ValueError, c.collect, *args, opener=opener, root=self.base)
        opener.assert_not_called()
        link = SyntheticLink()
        self.assertRaises(ValueError, preflight.query, link, b"invalid")
        self.assertFalse(link.sent)

    def test_safety_unknown_estop_and_exclusive_creation(self):
        for answers in (["", ""], ["是", "是"], ["否", "否"]):
            folder, ok = capture(self.base, SyntheticLink(), answers=ANSWERS[:4]+answers)
            self.assertFalse(ok)
            if not answers[0]:
                self.assertIsNone(data(folder)["estop"])
                self.assertIsNone(data(folder)["safety_ok"])
        with patch("experiments.recorder.uuid4") as uid, patch("experiments.recorder.datetime") as dt:
            from datetime import datetime, timezone
            dt.now.return_value = datetime.now(timezone.utc)
            uid.return_value.hex = "12345678"
            folder, _ = capture(self.base, SyntheticLink())
            before = {f: f.read_bytes() for f in folder.iterdir()}
            link = SyntheticLink()
            self.assertRaises(FileExistsError, capture, self.base, link)
            self.assertTrue(link.closed)
            self.assertEqual(before, {f: f.read_bytes() for f in folder.iterdir()})
