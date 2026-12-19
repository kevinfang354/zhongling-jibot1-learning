"""synthetic 清单、文件系统与假串口，只允许只读查询。"""
from contextlib import redirect_stdout
import io
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

from experiments import plans
from tools import preflight as pf

COMMIT = "a"*40


class Plans(unittest.TestCase):
    def test_grid_and_entry(self):
        for safe in (None, {}, {"2": [1500, 1500, 1600, 1610]}, {"2": [1500, 1501, 1502, 1510]}):
            self.assertRaises(ValueError, plans.generate, "E1", dict(safe=safe), COMMIT)
        params = dict(safe={"0": [1400, 1410, 1491, 1500], "2": [1500, 1510, 1590, 1600]})
        rows = plans.generate("E1", params, COMMIT)["rows"]
        self.assertEqual(len(rows), 72)
        self.assertEqual([r["axis"] for r in rows[::36]], [2, 0])
        for i in range(0, 72, 9):
            block = rows[i:i+9]
            self.assertTrue(block[0]["outside_entry"])
            self.assertTrue(all((r["target_p"]-r["required_start_p"])*r["direction"] > 0 for r in block))
            steps = [abs(r["target_p"]-r["required_start_p"]) for r in block[1:]]
            self.assertLessEqual(max(steps)-min(steps), 1)

    def test_designs_and_integrity(self):
        for step in (5, 15, True, -6):
            self.assertRaises(ValueError, plans.generate, "E2", dict(start_p=1500, step_p=step), COMMIT)
        for exp, params, key, n, groups in [
                ("E2", dict(start_p=1500, step_p=14), "duration_ms", 5, plans.e2.DURATIONS),
                ("E3", {}, "group", 10, plans.e3.GROUPS)]:
            plan = plans.generate(exp, params, COMMIT)
            self.assertEqual(plan, plans.generate(exp, params, COMMIT))
            plans.verify(plan, COMMIT)
            rows = plan["rows"]
            self.assertEqual(len(rows), n*len(groups))
            self.assertTrue(all(a[key] != b[key] for a, b in zip(rows, rows[1:])))
            for i in range(1, n+1):
                self.assertCountEqual([r[key] for r in rows if r.get("block", r.get("pair")) == i], groups)
            self.assertRaises(ValueError, plans.verify, plan, "b"*40)
            rows[0]["order"] += 1
            self.assertRaises(ValueError, plans.verify, plan, COMMIT)


class SyntheticLink:
    def __init__(self, replies):
        self.replies = iter(replies)
        self.sent = []
        self.closed = False

    def write(self, frame):
        self.sent.append(frame)
        return len(frame)

    def read_until(self, *args):
        return next(self.replies)

    def close(self):
        self.closed = True


class Preflight(unittest.TestCase):
    def test_queries(self):
        for v in (1, 2):
            replies = [f"@IPV{v}!".encode()] + [f"#{i:03d}P1500!".encode() for i in range(6)]
            if v == 1:
                replies[1] = b"@BUS:000:TX=1:RX=11:ERR=00:MS=5:HEX=" + b"@000P-P1500!".hex().encode()+b"!"
            link = SyntheticLink(replies)
            self.assertEqual(pf.probe("synthetic", [True]*4, lambda _: link)[1], [1500]*6)
            self.assertTrue(link.closed)
            self.assertEqual(link.sent, [b"$IPV!", b"$BUS:000!" if v == 1 else b"#000PRAD!"]+
                             [f"#{i:03d}PRAD!".encode() for i in range(1, 6)])
            self.assertRaises(ValueError, pf.query, link, b"$DST!")
            self.assertEqual(len(link.sent), 7)

    def test_fail_closed(self):
        for replies in ([b""], [b"@IPV3!"], [b"@IPV2!", b""], [b"@IPV2!", b"#000P2501!"],
                        [b"@IPV2!", b"#001P1500!"], [b"@IPV1!", b"@BUS_BUSY!"]):
            link = SyntheticLink(replies)
            self.assertRaises(ValueError, pf.probe, "synthetic", [True]*4, lambda _: link)
            self.assertTrue(link.closed)
            self.assertEqual(len(link.sent), len(replies))
        opener = Mock(side_effect=OSError("synthetic 占用"))
        for i in range(4):
            flags = [j != i for j in range(4)]
            self.assertRaises(ValueError, pf.probe, "synthetic", flags, opener)
        opener.assert_not_called()
        self.assertRaises(OSError, pf.probe, "synthetic", [True]*4, opener)
        opener.assert_called_once()
        with patch("serial.tools.list_ports.comports", return_value=[]), patch("serial.Serial") as serial:
            self.assertRaises(ValueError, pf.open_link, "synthetic")
            serial.assert_not_called()

    def test_readonly_paths(self):
        with TemporaryDirectory() as tmp, patch.object(plans, "head", return_value=COMMIT), \
                patch("subprocess.check_output", return_value=b"") as status:
            root = Path(tmp)
            runs, backup, plan = root/"runs", root/"backup", root/"synthetic.json"
            runs.mkdir()
            backup.mkdir()
            plan.write_text(plans.encode(plans.generate("E3", {}, COMMIT)))
            args = ("E3", plan, backup, 1, runs)
            self.assertEqual(pf.local(*args), [])
            self.assertFalse(list(runs.iterdir())+list(backup.iterdir()))
            self.assertTrue(pf.local("E3", plan, backup, 10**30, runs))
            self.assertTrue(pf.local("E3", None, backup, 1, runs))
            self.assertTrue(pf.local("E4", None, root/"absent", 1, runs))
            self.assertTrue(pf.local("E4", None, runs, 1, runs))
            with patch.object(pf, "writable", return_value=False):
                self.assertTrue(pf.local(*args))
            plan.write_text("{}")
            self.assertTrue(pf.local(*args))
            status.return_value = b"M synthetic"
            self.assertTrue(pf.local("E4", None, backup, 1, runs))

    def test_dry_run(self):
        with patch.object(pf, "local", return_value=[]), patch.object(pf, "probe") as probe, \
                redirect_stdout(io.StringIO()):
            self.assertEqual(pf.main(["--dry-run", "--backup", "synthetic", "--min-bytes", "1"]), 0)
            probe.assert_not_called()
