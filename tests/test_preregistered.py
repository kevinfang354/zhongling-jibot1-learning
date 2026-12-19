"""Synthetic only. 所有合成 run 均在隔离的临时目录内。"""
import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from xml.etree import ElementTree

from experiments.analysis import e1, e2, e3, e4, e5, e6
from experiments.analysis.common import paired_effect
from experiments.recorder import Recorder
from jibot.protocol import _checked

MODULES = (e1, e2, e3, e4, e5, e6)


def designs(n):
    if n == 1:
        for direction in (1, -1):
            for sweep in (1, 2):
                for p in list(range(1400, 1490, 10))[::direction]:
                    yield dict(direction=direction, sweep=sweep, start_p=p-10*direction)
    elif n == 2:
        for i in range(20):
            yield dict(start_p=1510, duration=(200, 400, 800, 1350)[i % 4])
    elif n == 4:
        for i in range(6):
            yield dict(pose=f"P{i}", power="synthetic")
    elif n == 6:
        yield dict(cell="C6", template_id="synthetic")
    else:
        for i in range(10):
            for group in (e3.GROUPS if n == 3 else e5.GROUPS):
                yield dict(pair=f"b{i}", group=group)


def synthetic(base, n, fault=None, single=False):
    exp = f"E{n}"
    for i, tags in enumerate(designs(n)):
        if single and i:
            break
        case = fault if not i else None
        group = tags.get("group")
        tags.update(batch="synthetic", condition="synthetic", synthetic=True)
        if n == 3:
            tags["stall_rule"] = "synthetic-v1"
        if n == 5:
            tags.update(firmware_sha256=("a" if group == "G" else "b")*64,
                        stall_rule=dict(frozen=True, span_px=1, min_pause_ms=80, max_gap_ms=40,
                                        windows_ms=[[0, 120]]))
        meta = dict(experiment=exp, tags=tags, commit="a"*40, dirty=False, ipv="@IPV2!",
                    settings={"synthetic": True}, recording_sha256="b"*64,
                    started_at=f"2026-01-01T00:00:{i:02d}+00:00")
        with Recorder(base/"runs"/exp, f"synthetic_{i:02d}", meta) as r:
            s = dict(status="ok", estop=case == "estop", safety_ok=True, settled=True,
                     nominal_p=[1500]*6)
            v = None

            def sample(axis, p, t, **kw):
                r.event("read", axis, None if case == "null" else p, t_ms=t, **kw)

            if n == 1:
                d = tags["direction"]
                p = tags["start_p"]+d*10
                s.update(hold_ok=True, limits_ok=True, no_extrapolation=True)
                r.event("target", 2, p, 400, t_ms=0)
                for t in (800, 900, 1000):
                    sample(2, p+d+(6 if case == "repeat" else 0), t)
            elif n == 2:
                d = tags["duration"]
                r.event("target", 2, 1500, d, t_ms=0)
                sample(2, 1510, 10)
                sample(2, 1504, d if case == "late" else 100)
                for t in (d+10, d+50, d+100):
                    sample(2, 1500, t)
            elif n == 4:
                v = dict(same_plane=case != "plane", fixed_view=True, zero_stable=True,
                         clearance_verified=True, uncertainty_mm=.5, mm_per_px=.2, frames=[])
                for sec in e4.TIMES:
                    v["frames"].append(dict(s=sec, ruler_mm=60-sec/10, firmware_mm=65,
                                            cad_mm=80, image=f"synthetic_{sec}"))
                    for j in (1,2,3):
                        for k in range(3):
                            sample(j, 1500, sec*1000+j*10+k, sample_s=sec)
            else:
                if n == 5:
                    frame = _checked(("$IP"+group+"1234").encode()).decode()
                    r.event("packet", None, None, t_ms=0, frame=frame)
                    s.update(start_ack=e5.ACK[group], ipev="@IPE1!", lease_ok=True,
                             no_late_abort=True, estop_verified=True, no_extra_compensation=True)
                    samples = [[t, 0 if group == "G" else t] for t in (0,40,80,120)]
                    if case == "gap":
                        samples.pop(1)
                    v = dict(source="side_video", synchronized=True, fixed_view=True,
                             windows=[dict(start_ms=0, end_ms=120, samples=samples)])
                else:
                    r.event("target", 2, 1500, 400, t_ms=0)
                    if n == 3:
                        s.update(calibration_ok=True, no_visual_move=True,
                                 command_p=[1500]*6, stall_ms=80)
                        if group == "preview":
                            v = dict(confirmed=True, preview_available=True, vision_xy_mm=[4,0],
                                     relative_fk_xy_mm=[4,0])
                    else:
                        s.update(jaw_verified=True, return_authorized=True, no_contact=True,
                                 no_slip=case != "slip", returned_with_block=True)
                        v = dict(four_points_stable=True, unique_yellow=True, hover_aligned=True,
                                 confirmed=True, offset_xy_mm=[3,4], final_location="synthetic")
                for j in range(6):
                    error = 4 if j == 2 and group == "baseline" else 0
                    if fault == "worse" and j == 1 and group == "feedforward":
                        error = 1
                    for k in range(3):
                        sample(j, 1500+error, 1000+j*10+k, endpoint=True)
            r.finish(s, v)


class Synthetic(unittest.TestCase):
    def test_complete_and_immutable(self):
        for n, module in enumerate(MODULES, 1):
            with self.subTest(n=n), TemporaryDirectory() as tmp:
                base = Path(tmp)
                synthetic(base, n)
                raw = {f:f.read_bytes() for f in (base/"runs").rglob("*") if f.is_file()}
                ok, report = module.run(base)
                self.assertTrue(ok, report)
                self.assertEqual(raw, {f:f.read_bytes() for f in raw})
                if n in (3, 5):
                    self.assertIn("95% bootstrap CI", report)
                if n == 4:
                    ElementTree.parse(base/"figures/E4_height.svg")
                with next((base/"tables").glob("*.csv")).open(encoding="utf8") as f:
                    rows = list(csv.DictReader(f))
                self.assertTrue(all(r["run_id"].startswith("synthetic_") for r in rows))
                if n == 1:
                    self.assertEqual(float(rows[0]["backlash_p"]), 2)
                if n == 5:
                    self.assertEqual(rows[1]["paired_delta"], "-120")
                if n == 6:
                    self.assertEqual(float(rows[0]["offset_mm"]), 5)

    def test_abort_missing_null_short_each_sop(self):
        for n, module in enumerate(MODULES, 1):
            for fault in ("estop", "missing", "null", "short"):
                with self.subTest(n=n, fault=fault), TemporaryDirectory() as tmp:
                    base = Path(tmp)
                    if fault != "short" or n != 6:
                        synthetic(base, n, fault, single=True)
                    if fault == "missing":
                        next(base.rglob("vision.json")).unlink()
                    ok, report = module.run(base)
                    self.assertFalse(ok, report)
                    if fault != "short":
                        self.assertIn("失败或无效 1 次", report)
                    if fault == "missing":
                        self.assertIn("缺文件 vision.json", next((base/"tables").glob("*.csv")).read_text(encoding="utf8"))

    def test_decision_boundaries(self):
        for n, fault in ((1, "repeat"), (2, "late"), (3, "worse"), (4, "plane"),
                         (5, "gap"), (6, "slip")):
            with self.subTest(n=n), TemporaryDirectory() as tmp:
                base = Path(tmp)
                synthetic(base, n, fault)
                ok, report = MODULES[n-1].run(base)
                self.assertEqual(ok, n == 2, report)
                if n == 2:
                    self.assertIn("删失 20%，迟到 1 次", report)
        self.assertIn("p=1（非零对 0）", paired_effect([0]*10))
