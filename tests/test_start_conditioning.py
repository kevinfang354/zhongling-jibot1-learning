"""Synthetic records only. No archived logs or devices required."""
from datetime import datetime
from pathlib import Path
import tempfile
import unittest

from tools import analyze_start_conditioning as sc


class AuditTests(unittest.TestCase):
    def test_schedule(self):
        rows = sc.schedule()
        self.assertEqual(len(rows), 48)
        self.assertEqual(rows[41]["file"], "run_42_elbow_p21.json")
        for i in range(0,48,8):
            self.assertEqual(sorted(x["order"] for x in rows[i:i+8:2]), ["EF","EF","FE","FE"])

    def test_stdout(self):
        text = (f"PREP before pose {sc.START} 模型\nPREP pre-trigger pose {sc.START} "
                "residual001/002=+0/+0 ΔZ +0.0 mm stable=False\n01 p01 elbow NOT_STARTED not_stable")
        for enc in ("utf8","gb18030"):
            self.assertFalse(sc.stdout_rows(text.encode(enc))[0]["stable"])
        for bad in (text+text.replace("01 p01","03 p01"), text.replace("+0/","+1/"),
                    text.split("\n",1)[1], text.split("01 p01")[0]):
            with self.assertRaises(ValueError):
                sc.stdout_rows(bad.encode())

    def test_precedence(self):
        meta = dict(reason="",span=0,dp=[-5,5,0])
        self.assertEqual(sc.gate(meta, True), "")
        meta.update(dp=[-6,1,0], reason="guard")
        self.assertEqual(sc.gate(meta, False), "not_stable")
        self.assertEqual(sc.gate(meta, True), "start_residual_out_of_+-5")
        meta.update(dp=[1,1,-11])
        self.assertEqual(sc.gate(meta, True), "hold_guard:guard")

    def test_rolling(self):
        log = [dict(t="11:00:00",text="002 → P1999（800 ms）"),
               dict(t="11:00:05",text="002 闭环校正：目标 1999，实测 1994，补偿到 2004（180 ms）"),
               dict(t="11:00:17",text="计划（另计回起点）")]
        moves,_ = sc.current_log(log,datetime(2026,1,1,11,0,1),datetime(2026,1,1,11,0,17))
        self.assertEqual([m["corrected"] for m in moves], [2004])

    def test_matching(self):
        a,b = sc.schedule()[:2]
        for r in (a,b):
            r.update(status="completed",start=[0]*6,end=[0]*6,reset_count=1,clean=True)
        b["start"][2] = 1
        self.assertTrue(sc.pair_rows([a,b])[0]["eligible"])
        for change in (dict(clean=False),dict(reset_count=2),dict(start=[0,0,2,0,0,0]),
                       dict(status="failed"),dict(status="unattempted")):
            self.assertFalse(sc.pair_rows([a,dict(b,**change)])[0]["eligible"])

    def test_duplicate_keys(self):
        with tempfile.TemporaryDirectory() as root:
            f = Path(root)/"attempts.jsonl"
            f.write_text('{"seq":1,"seq":2}', encoding="utf8")
            with self.assertRaises(ValueError):
                sc.lines(f)
