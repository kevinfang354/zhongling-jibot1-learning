"""synthetic 成本台账，不写真实统计目录。"""
from datetime import datetime, timedelta, timezone
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from experiments.analysis import cost


def synthetic():
    start = datetime(2026, 1, 1, tzinfo=timezone.utc)
    times = [(start+timedelta(minutes=i)).isoformat() for i in range(5)]
    plan = dict(id="plan", cells=["A", "B"], cell_count=2, budget=1, operator="synthetic",
                block="synthetic", placement="synthetic", demo_start="a", demo_end="b")
    attempts = []
    for i, (cell, group) in enumerate(zip("AABB", ("transfer", "reteach", "reteach", "transfer"))):
        attempts.append(dict(id=f"a{i}", run_id=f"synthetic_{i}", cell=cell, group=group,
                             template_id=f"d{i}" if group == "reteach" else "t", people=1,
                             start=times[i], end=times[i+1], passed=True, failure_stage=None,
                             teach=0 if i == 3 else 1, wait=1 if i == 3 else 0,
                             reteach=0, review=0, locate=0, verify=0, failure=0))
    calibration = [dict(id="cal", start=times[0], end=times[1], version="synthetic", change="a",
                        verification="b", failed_min=0, probe_min=1, person_min=1, recalibrations=0)]
    bom = [dict(id=f"b{i}", part=part, ownership="existing" if i else "new", currency="CNY",
                date="2026-01-01", receipt="synthetic", model="synthetic", qty=1, unit_price=1.2)
           for i, part in enumerate(cost.PARTS)]
    return dict(synthetic=True, plan=plan, attempts=attempts, calibration=calibration, bom=bom)


class Costs(unittest.TestCase):
    def test_paired_and_immutable(self):
        with TemporaryDirectory() as tmp:
            src = Path(tmp)/"synthetic.json"
            src.write_text(json.dumps(synthetic()))
            raw = src.read_bytes()
            rows = cost.run(src, Path(tmp)/"tables")
            self.assertEqual(raw, src.read_bytes())
            self.assertTrue(all(r[0] == "synthetic" and r[-1].startswith("plan") for r in rows))
            self.assertIn(["synthetic", "单模板覆盖", "transfer/t", "2/2", "格/预登记格", "plan,a0,a3"], rows)
            self.assertEqual(next(r[3] for r in rows if r[1] == "教学节省"), .5)
            self.assertIn("synthetic", (Path(tmp)/"tables/C1_cost.md").read_text("utf8"))

    def test_failure_and_unknown(self):
        d = synthetic()
        d["attempts"][-1].update(passed=False, failure_stage="滑落")
        for r in d["attempts"][1:3]:
            r.update(teach=0, wait=1)
        d["bom"][1].pop("receipt")
        rows = cost.analyze(d)
        self.assertIn("1/2", [r[3] for r in rows if r[2] == "transfer/t"])
        self.assertIn("失败/滑落", str(rows))
        self.assertEqual(next(r[3] for r in rows if r[1] == "教学节省"), "不估")
        self.assertIn("unknown", [r[3] for r in rows if r[1] == "BOM 小计"])

    def test_invalid(self):
        for mutate in (lambda d: d["attempts"].pop(), lambda d: d["attempts"].reverse(),
                       lambda d: d["attempts"][3].update(cell="A"),
                       lambda d: d["attempts"][2].update(run_id="synthetic_0"),
                       lambda d: d["attempts"][3].update(reteach=1, wait=0),
                       lambda d: d["bom"][0].update(currency=""), lambda d: d["bom"][0].update(date="")):
            d = synthetic()
            mutate(d)
            self.assertRaises(ValueError, cost.analyze, d)

    def test_empty(self):
        with TemporaryDirectory() as tmp:
            self.assertEqual(cost.run(cost.BASE/"templates/C1_cost.json", tmp), [])
            self.assertIn("无数据", (Path(tmp)/"C1_cost.md").read_text("utf8"))
