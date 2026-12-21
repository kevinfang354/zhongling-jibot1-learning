"""合成三条件记录，所有输入均在临时目录生成。"""
from contextlib import redirect_stderr
import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from tools import analyze_arm_ablation as audit
from tools.analyze_endpoint import COLUMNS


def endpoints(t, error):
    return [[t+6*i+a, "endpoint", a, 1500+(error if a == 2 else 0), None]
            for i in range(3) for a in range(6)]


def start(error):
    return {"text": "起点核对通过，实测减目标 P · "+" ".join(
        f"{a:03}={error if a == 2 else 0:+d}" for a in range(6))}


class AblationTest(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.pose = [1500]*6
        self.check = dict(ok=True, events=1, commands={f"{a:03}": int(a == 2) for a in range(6)})
        self.plan = [dict(seq=i, group=g, condition=g, tier="standard", pair=1)
                     for i, g in enumerate(audit.GROUPS, 1)]
        self.write("run_plan.json", self.plan)
        self.write("plan_check.json", dict(start=self.pose, nominal=self.pose,
                                         checks={g: self.check for g in audit.GROUPS}))
        late = {"text": "运动段调度最大延迟 2 ms（电脑端）"}
        for tag in self.plan:
            n = tag["seq"]
            error = 7 if n == 1 else -3
            trace = dict(columns=COLUMNS, samples=[[10, "target", 2, 1500, 100]]+endpoints(600, error))
            self.name = f"run_{n:02}_{tag['group']}_p01.json"
            self.data = dict(**tag, trace=trace, bad=False, log=[start(8), late, start(-2), late],
                             resets=[dict(phase="before", reset=True, metrics=dict(reason="测试")),
                                     dict(phase="after")], time=f"2026-12-21T10:40:0{4-n}")
            self.data["endpoint"] = self.one()["endpoint"]
            self.write(self.name, self.data)

    def one(self):
        return audit.audit_run(self.data, self.name, self.pose, self.pose, self.check)

    def write(self, name, data):
        (self.root/name).write_text(json.dumps(data), encoding="utf8")

    def test_raw_only_rolling_log_and_execution_order(self):
        result = audit.analyze(self.root)
        self.assertEqual(result["actual"], [3, 2, 1])
        self.assertEqual(result["complete_pairs"], 1)
        self.assertEqual(result["summary"]["comparisons"]["full_vs_baseline"]["abs_002"]["median"], -4)
        self.assertEqual(result["runs"][0]["change"][2], 9)
        self.assertEqual(result["runs"][1]["resets"], 1)
        self.assertIn("实际顺序与计划不符", audit.render(result))
        self.assertIn("summary.json", result["missing_references"])

    def test_reference_cannot_change_result(self):
        self.data["summary"] = self.one()["summary"]
        self.data["summary"]["residual_final"]["2"] = 99
        self.write(self.name, self.data)
        self.write("summary.json", {"complete": False})
        (self.root/"per_run.csv").write_text(f"file,late_ms\n{self.name},55\n", encoding="utf8")
        result = audit.analyze(self.root)
        self.assertEqual(result["runs"][-1]["end"][2], -3)
        diff = "\n".join(result["differences"])
        for key in ("residual_final.2", "summary.json.complete", "per_run.csv."+self.name+".late_ms"):
            self.assertIn(key, diff)

    def test_missing_read_breaks_pair(self):
        self.data["trace"]["samples"].pop()
        self.write(self.name, self.data)
        result = audit.analyze(self.root)
        self.assertFalse(result["summary"]["complete"])
        self.assertEqual(result["complete_pairs"], 0)
        self.assertEqual(result["summary"]["comparisons"], {})

    def test_fix_after_first_endpoint(self):
        for kind in ("target", "fix"):
            self.data["trace"]["samples"][1:] = endpoints(600, 23)+[[700, kind, 2, 1480, 100]]+endpoints(1300, 1)
            run = self.one()
            self.assertTrue(run["fix_triggered"])
            self.assertEqual(run["summary"]["residual_first"]["2"], 23)
            self.assertEqual(run["end"][2], 1)
            self.assertEqual(run["sent_axis_commands"], 1)
            self.assertEqual(run["endpoint_reads"], 36)

    def test_tolerance_and_stability_are_separate(self):
        self.data["trace"]["samples"][1:] = endpoints(600, -19)
        self.assertFalse(self.one()["within"])
        self.assertTrue(self.one()["stable"])
        self.data["trace"]["samples"][1][3] += 5
        self.assertFalse(self.one()["stable"])

    def test_missing_log_or_reset(self):
        late = self.data["log"].pop()
        with self.assertRaisesRegex(ValueError, "调度"):
            self.one()
        self.data["log"].append(late)
        self.data["resets"].pop()
        with self.assertRaisesRegex(ValueError, "复位"):
            self.one()

    def test_incomplete_or_duplicate_plan(self):
        (self.root/self.name).unlink()
        self.assertEqual(len(audit.analyze(self.root)["summary"]["failures"]), 1)
        self.write("run_plan.json", self.plan+self.plan[:1])
        with self.assertRaisesRegex(ValueError, "重复"):
            audit.analyze(self.root)

    def test_command_mismatch_rejected(self):
        with self.assertRaisesRegex(ValueError, "目标"):
            audit.audit_run(self.data, self.name, self.pose, self.pose, self.check, [(10, [(2, 1499, 100)])])

    def test_output_outside_logs_rejected(self):
        target = self.root/"outside"
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            audit.main([str(self.root), "--out", str(target)])
        self.assertFalse(target.exists())
