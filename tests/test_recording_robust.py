"""合成示教的异常护栏、几何拟合与默认规划回归。"""
from copy import deepcopy
from dataclasses import replace
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

import smooth_motion as sm


def synthetic():
    xy = [(0, 0)]*6 + [(10*i, 0) for i in range(1, 21)] + [(200, 0)]*6
    xy += [(200, 10*i) for i in range(1, 11)] + [(200+10*i, 100) for i in range(1, 11)]
    xy += [(300, 100)]*6
    return [[100*i, [1500, 1500+x, 1500+y, 1500, 1500, 1500]] for i, (x, y) in enumerate(xy)]


class Robust(unittest.TestCase):
    def setUp(self):
        self.rows = synthetic()
        self.cfg = replace(sm.params_for(), robust_p=16)

    def test_spike_path_and_anchors(self):
        dirty = deepcopy(self.rows)
        dirty[14][1][1] += 30
        _, reference, strokes = sm.clean(self.rows)
        _, before, _ = sm.clean(dirty)
        _, after, actual = sm.clean(dirty, self.cfg)
        self.assertEqual(actual, strokes)
        error = np.abs(before-reference).max()
        self.assertGreater(error, 15)
        self.assertLessEqual(np.abs(after-reference).max(), 0.3*error)
        samples, events, info = sm.plan(dirty, self.cfg)
        sm.check_events(self.rows[0][1], events, self.cfg)
        self.assertEqual(info["processing"][0]["changes"][0]["replacement"], 1590)
        self.assertEqual(samples, sm.plan(self.rows)[0])
        self.assertEqual(samples[0][1], dirty[0][1])
        self.assertEqual(samples[-1][1], dirty[-1][1])
        for a, b in sm.static_ranges(np.array([p for _, p in dirty])):
            np.testing.assert_array_equal(after[a:b+1], reference[a:b+1])
        self.assertEqual(dirty[14][1][1], 1620)

    def test_two_axes_count_once_at_density_limit(self):
        rows = deepcopy(self.rows[5:17])
        for i in (2, 5, 8):
            for axis in (1, 2):
                rows[i][1][axis] += 22
        cfg = replace(self.cfg, robust_p=12)
        _, _, _, details = sm.prepare_recording(rows, cfg)
        self.assertEqual(details[0]["marked"], 3)
        self.assertEqual(len(details[0]["changes"]), 6)
        self.assertEqual(sm.plan(rows, cfg)[1], sm.plan(self.rows[5:17])[1])

    def test_damping(self):
        dirty = deepcopy(self.rows)
        for i, value in enumerate([30, 16, 22], 12):
            dirty[i][1][2] += value
        _, _, info = sm.plan(dirty, self.cfg)
        self.assertEqual(info["processing"][0]["marked"], 1)
        self.assertEqual(info["processing"][0]["changes"][0]["replacement"], 1508)

    def test_skip_three_and_density(self):
        for changes, reason in [({12: 30, 13: -30, 14: 30}, "连续"),
                                ({i: 30 for i in range(8, 24, 3)}, "30%")]:
            rows = deepcopy(self.rows)
            for i, x in changes.items():
                rows[i][1][1] += x
            _, poses, _, details = sm.prepare_recording(rows, replace(self.cfg, fit_p=4))
            first = details[0]
            self.assertIn(reason, first["skipped"])
            self.assertEqual(first["changes"], [])
            self.assertEqual(first["before"], first["after"])
            np.testing.assert_array_equal(poses, sm.clean(rows)[1])

    def test_rdp_keeps_turn_and_ends(self):
        rows = deepcopy(self.rows)
        rows[36][1][1] += 4
        cfg = replace(sm.params_for(), fit_p=4)
        _, poses, strokes, details = sm.prepare_recording(rows, cfg)
        self.assertEqual(details[0]["after"], 2)
        self.assertEqual(details[1]["keep"], [31, 41, 51])
        for (a, b), d in zip(strokes, details):
            self.assertEqual((d["keep"][0], d["keep"][-1]), (a, b))
        self.assertEqual(poses[41].tolist(), rows[41][1])
        _, events, _ = sm.plan(rows, cfg)
        sm.check_events(rows[0][1], events, cfg)

    def test_merged_hold_and_closed_path(self):
        rows = self.rows[:28] + self.rows[32:]
        for i, row in enumerate(rows):
            row[0] = i*100
        cfg = replace(self.cfg, fit_p=1000)
        _, _, strokes, details = sm.prepare_recording(rows, cfg)
        self.assertEqual(len(strokes), 1)
        self.assertTrue({25, 26, 27} <= set(details[0]["keep"]))
        loop = self.rows[:26] + self.rows[24:4:-1]
        loop = [[100*i, p] for i, (_, p) in enumerate(loop)]
        self.assertTrue(sm.plan(loop, replace(cfg, robust_p=0))[1])

    def test_params(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"smooth_params.json"
            for key in ("robust_p", "fit_p"):
                for value in [-1, float("nan"), float("inf"), "2", True, None]:
                    path.write_text(json.dumps({key: value}))
                    with self.assertRaisesRegex(ValueError, key):
                        sm.load_params(path)
            cfg = sm.params_dict(replace(self.cfg, fit_p=2.5))
            path.write_text(json.dumps(cfg))
            self.assertEqual(sm.params_dict(sm.load_params(path)), cfg)

    def test_real_defaults(self):
        path = Path(sm.__file__).parent/"teach_recording.json"
        if not path.is_file():
            self.skipTest("未附实录")
        rows = json.loads(path.read_text(encoding="utf-8"))["points"]
        for tier in sm.TIERS:
            cfg = sm.params_for(tier)
            self.assertEqual((cfg.robust_p, cfg.fit_p), (0, 0))
            self.assertEqual(sm.plan(rows, tier=tier)[:2],
                             sm.plan(rows, replace(cfg, robust_p=0, fit_p=0))[:2])
