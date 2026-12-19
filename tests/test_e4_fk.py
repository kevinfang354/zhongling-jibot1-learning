"""仅离线模型与合成脉冲。"""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from tools import e4_fk


class Heights(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.absent = Path(tmp.name)/"absent.json"

    def test_zero_and_sources(self):
        result = e4_fk.heights([[1500]*6], self.absent)
        self.assertIsNone(result["calibration"])
        row = result["frames"][0]
        self.assertAlmostEqual(row["firmware_mm"], 480)
        self.assertAlmostEqual(row["cad_mm"], 430.5)
        self.assertAlmostEqual(row["firmware_mm"]-row["cad_mm"], 50, delta=1)
        self.assertEqual(row["sources"], ["固件标称"]*4 + ["未知"]*2)
        self.assertEqual(row["delta_cad_mm"], 0)

    def test_bending_and_determinism(self):
        for axis in (2, 3):
            samples = [[1500]*6 for _ in range(3)]
            for i, sample in enumerate(samples):
                sample[axis] += 50*i
            rows = e4_fk.heights(samples, self.absent)["frames"]
            self.assertEqual(rows, e4_fk.heights(samples, self.absent)["frames"])
            for key in ("firmware_mm", "cad_mm"):
                self.assertGreater(rows[0][key], rows[1][key])
                self.assertGreater(rows[1][key], rows[2][key])
                self.assertAlmostEqual(rows[2]["delta_"+key], rows[2][key]-rows[0][key])

    def test_offline_cli(self):
        out = io.StringIO()
        with patch("validate_model.SerialLink") as serial, redirect_stdout(out):
            e4_fk.main(["--pulses", *(["1500"]*6)]*2)
        serial.assert_not_called()
        self.assertEqual(len(json.loads(out.getvalue())["frames"]), 2)

    def test_invalid_pulses(self):
        for sample in ([], [1500]*5, [1500]*7, [True]*6, [1500.0]*6, [499]*6, [2501]*6):
            self.assertRaises(ValueError, e4_fk.heights, [sample], self.absent)
