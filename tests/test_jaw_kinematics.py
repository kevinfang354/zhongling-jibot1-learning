"""Offline regression checks against the actual Jibot1 CAD."""
import math
from pathlib import Path
import sys
import unittest

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from jaw_kinematics import JawKinematics
from twin_server import MODEL_XML


class TestJaw(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = mujoco.MjModel.from_xml_path(str(MODEL_XML))
        cls.motion = JawKinematics(cls.model)

    def setUp(self):
        self.data = mujoco.MjData(self.model)
        self.settings = {"jaw": {"open": 1240, "closed": 1444, "max_deg": 35.0},
                         "axes": {"005": {"ppd": 7.41}}}

    def span(self, p):
        d = self.data
        d.qpos[:5] = [0.2, -0.5, 1.1, 0.6, -0.3]
        before = d.qpos[:5].copy()
        self.motion.apply(d.qpos, p, self.settings)
        mujoco.mj_forward(self.model, d)
        self.assertTrue(np.array_equal(d.qpos[:5], before))
        self.assertAlmostEqual(d.joint("axis005").qpos[0], -d.joint("jaw_gear_left").qpos[0])
        for side in "rl":
            delta = d.site("jaw_loop_"+side).xpos - d.site("link_loop_"+side).xpos
            self.assertLess(np.linalg.norm(delta), 1e-6)
        for i in range(5, 11):
            low, high = self.model.jnt_range[i]
            self.assertTrue(low-1e-9 <= d.qpos[i] <= high+1e-9)
        return 1000*np.linalg.norm(d.site("tip_r").xpos-d.site("tip_l").xpos)

    def test_stroke(self):
        widths = [self.span(p) for p in range(1444, 1239, -1)]
        self.assertTrue(np.all(np.diff(widths) > 0))
        self.assertAlmostEqual(widths[0], 29.035, places=2)
        self.assertAlmostEqual(widths[-1], 51.45, places=2)
        self.assertEqual(self.span(2500), widths[0])
        self.assertEqual(self.span(500), widths[-1])

    def test_reverse_and_zero_span(self):
        a, b = self.span(1240), self.span(1444)
        self.settings["jaw"].update(open=1444, closed=1240)
        self.assertAlmostEqual(self.span(1444), a)
        self.assertAlmostEqual(self.span(1240), b)
        self.settings["jaw"]["open"] = 1240
        self.assertAlmostEqual(self.span(1500), b)

    def test_limits(self):
        self.settings["jaw"].update(open=500, closed=2500, max_deg=80)
        self.span(500)
        self.assertAlmostEqual(self.data.joint("axis005").qpos[0], self.motion.high)
        self.settings["jaw"]["max_deg"] = 10
        self.span(500)
        self.assertAlmostEqual(self.data.joint("axis005").qpos[0], self.motion.low+math.radians(10))

