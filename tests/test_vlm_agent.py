"""VLM proposal validation tests.  No network or camera."""

import sys
import unittest
from pathlib import Path

BASE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(BASE))

import vlm_agent  # noqa: E402

SCENE = {
    "blocks": {
        "黄色": {"count": 1, "cubes": [{"cell": "C3", "in_area": True, "stable": True}]},
        "红色": {"count": 2, "cubes": [
            {"cell": "C1", "in_area": True, "stable": None},
            {"cell": "D1", "in_area": True, "stable": None}]},
        "绿色": {"count": 1, "cubes": [{"cell": "A1", "in_area": False, "stable": None}]},
    },
    "area": {"cells": ["C3", "G3", "C6", "G6"], "confirmed": True},
    "routes": ["C3"], "state": {"busy": False},
}


class ProposalValidationTest(unittest.TestCase):
    def test_unique_in_area_color_is_accepted(self):
        result = vlm_agent.validate_proposal(
            {"skill": "pick", "args": {"color": "黄色"}, "say": "抓黄色", "confidence": 0.9}, SCENE)
        self.assertEqual(result["cell"], "C3")
        self.assertEqual(result["args"], {"color": "黄色"})
        self.assertEqual(result["confidence"], 0.9)

    def test_absent_color_is_rejected(self):
        with self.assertRaises(ValueError):
            vlm_agent.validate_proposal(
                {"skill": "pick", "args": {"color": "蓝色"}}, SCENE)

    def test_ambiguous_color_is_rejected(self):
        with self.assertRaises(ValueError):
            vlm_agent.validate_proposal(
                {"skill": "pick", "args": {"color": "红色"}}, SCENE)

    def test_outside_area_is_rejected(self):
        with self.assertRaises(ValueError):
            vlm_agent.validate_proposal(
                {"skill": "pick", "args": {"color": "绿色"}}, SCENE)

    def test_unsaved_calibration_is_rejected(self):
        scene = {**SCENE, "area": {**SCENE["area"], "confirmed": False}}
        with self.assertRaises(ValueError):
            vlm_agent.validate_proposal(
                {"skill": "pick", "args": {"color": "黄色"}}, scene)

    def test_non_pick_skills(self):
        release = vlm_agent.validate_proposal({"skill": "release"}, SCENE)
        self.assertEqual(release["skill"], "release")
        ask = vlm_agent.validate_proposal(
            {"skill": "ask", "args": {"question": "抓哪个颜色？"}}, SCENE)
        self.assertEqual(ask["args"]["question"], "抓哪个颜色？")
        refuse = vlm_agent.validate_proposal(
            {"skill": "refuse", "args": {"reason": "没有蓝色"}}, SCENE)
        self.assertTrue(refuse["say"])

    def test_unknown_skill_is_rejected(self):
        with self.assertRaises(ValueError):
            vlm_agent.validate_proposal({"skill": "move_arm", "args": {}}, SCENE)

    def test_parse_fenced_and_wrapped_json(self):
        parsed = vlm_agent.parse_content(
            '好的：\n```json\n{"skill":"release"}\n```')
        self.assertEqual(parsed["skill"], "release")


if __name__ == "__main__":
    unittest.main()
