"""同一组合成录制和轨迹经过各离线入口，禁止依赖实验归档。"""
from contextlib import redirect_stderr, redirect_stdout
from dataclasses import replace
from io import StringIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import smooth_motion as sm
from test_analyze_stream_trace import check, GOAL, trace
from test_axis_bias import synthetic
from test_smooth_bias import track
from tools import analyze_stream_timing as timing, analyze_stream_trace as stream
from tools import audit_bias_route as audit, bench_plan, check_recording, fuzz_planner
from tools import offline_report as report, sensitivity_bias_gate as gates, verify_experiment_archive as archive


class Consistency(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def put(self, name, data):
        path = self.root/name
        path.write_text(json.dumps(data), encoding="utf8")
        return path

    def test_planning_agrees_on_accept_and_reject(self):
        table = synthetic()
        for end in (2050, 2070):
            points = track(2, 2150, end)
            rows = gates.scan(points, table, (12,))
            bench = bench_plan.benchmark(points, 1, table)["results"][1::2]
            for scan, measured in zip(rows, bench, strict=True):
                actual = audit.audit(points, table, scan["tier"], plan=True)["plan"]
                for key in ("ok", "reason", "bias_compensation", "events", "duration_ms"):
                    self.assertEqual(scan.get(key), actual.get(key))
                    self.assertEqual(measured.get(key), actual.get(key))
            self.assertEqual(rows[0]["ok"], end == 2050)

    def test_pairing_residual_timing_and_archive(self):
        index = []
        self.put("e3_route_full_coverage.json", {"points": [[0, GOAL]]})
        for pair in range(1, 11):
            for group, err in zip(stream.GROUPS, (-8, 3)):
                data = trace(err)
                data["samples"][:1] = [[5, "target", 2, 1495, 100], [100, "target", 2, 1490, 100]]
                name = f"{pair}-{group}.json"
                self.put(name, data)
                index.append(dict(file=name, group=group, pair=pair))
        path = self.put("e3_gate_index.json", index)
        runs = [stream.analyze(report.read_json(p), GOAL, name=p.name, meta=m)
                for p, m in stream.inputs([], path)]
        result = stream.summarize(runs)
        self.assertEqual(result["axes"]["002"]["delta"], [-5]*10)
        self.assertEqual(result["timing_failures"], 20)
        self.assertEqual(list(archive.paired(self.root, "gate"))[1][:9], [-8]*3+[3]*3+[8, 3, -5])
        stats = timing.stats(timing.align(data, [(0, [(2, 1495, 100)]), (100, [(2, 1490, 100)])], name))
        self.assertEqual(stats["early_ms"], 0)
        self.assertEqual(stats["below_duration"], len(runs[0]["overlaps"]))
        self.assertEqual(stats["worst"]["margin"], -runs[0]["overlaps"][0]["early_ms"])
        data["samples"] = data["samples"][:-1]
        self.put(name, data)
        with self.assertRaisesRegex(ValueError, "配对"):
            list(archive.paired(self.root, "gate"))

    def test_missing_bad_and_consistent(self):
        with patch.object(archive, "repository", return_value=["synthetic"]):
            result = archive.verify(archive.ROOT, self.root)
            self.assertEqual(result["exit"], 3)
            self.assertEqual({x["status"] for x in result["checks"]}, {archive.OK, archive.MISSING})
            self.put("e3_route_full_coverage.json", {"points": []})
            result = archive.verify(archive.ROOT, self.root)
            self.assertEqual(result["exit"], 1)
            self.assertIn(archive.BAD, {x["status"] for x in result["checks"]})

    def test_bad_plan_metadata_is_not_a_match(self):
        points = track(2, 2150, 2050)
        table = synthetic()
        _, events, info = sm.plan(points, replace(sm.params_for(), bias_table=table))
        data = trace()
        data["samples"] = [[t, "target", *frame] for t, frames in events for frame in frames]
        data["samples"] += check(info["duration_ms"]+1)
        index = self.put("index.json", [dict(file="run.json", group="feedforward", tier="standard")])
        for bad in (["stream"], dict(info, params=[]), dict(info, bias_compensation="yes"),
                    dict(info, bias_compensation={"enabled": "false"}),
                    dict(info, bias_compensation=dict(info["bias_compensation"], gated={"002": 50}))):
            self.put("run.json", dict(trace=data, smooth_info=bad))
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                timing.analyze(index, points, table, 12)

    def test_duplicate_keys_and_escaping_manifest(self):
        path = self.root/"input.json"
        path.write_text('{"points":[],"points":'+json.dumps(track(2, 2150, 2050))+'}')
        for read in (report.read_json, check_recording.read_recording):
            with self.assertRaisesRegex(ValueError, "重复"):
                read(path)
        for i in (0, 1):
            rows = track(2, 2150, 2050)
            if i:
                rows[0][1][0] = 10**400
            else:
                rows[1][0] = 10**400
            with self.assertRaises(ValueError):
                check_recording.read_recording(self.put("huge.json", rows))
        for name in ("../outside.json", str(self.root/"absolute.json"), ""):
            with self.assertRaises(ValueError):
                list(stream.inputs([], self.put("index.json", [dict(file=name)])))

    def test_cli_outputs_fail_closed(self):
        src = self.put("points.json", track(2, 2150, 2050))
        before = src.read_bytes()
        with redirect_stderr(StringIO()), redirect_stdout(StringIO()):
            for dest in (self.root, report.ROOT/"logs/../docs/forbidden-r16"):
                with self.assertRaises(SystemExit) as raised:
                    fuzz_planner.main(["--count", "1", "--out", str(dest)])
                self.assertEqual(raised.exception.code, 2)
                self.assertNotEqual(check_recording.main([str(src), "--out", str(dest)]), 0)
        self.assertEqual(src.read_bytes(), before)
        self.assertFalse((report.ROOT/"docs/forbidden-r16").exists())
