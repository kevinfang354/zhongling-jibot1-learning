import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from tools import verify_experiment_archive as archive
from tools.analyze_endpoint import COLUMNS


class Archive(unittest.TestCase):
    def test_missing_and_short(self):
        with tempfile.TemporaryDirectory() as d, patch.object(archive, "repository", return_value=[]):
            logs = Path(d)
            def result():
                return archive.verify(archive.ROOT, logs)
            self.assertEqual(result()["exit"], 3)
            (logs/"short_route_feedforward.json").write_text(json.dumps({"points": [[0, [1500]*6]]}))
            for i, (x, y) in enumerate([(0, 6), (-1, 8)], 1):
                rows = [[0, "target", 1, 1500, 100]]
                rows += [[110+j, "endpoint", j%6, 1500+[0, x, y, 0, 0, 0][j%6], None]
                         for j in range(18)]
                path = logs/f"short_ff_bias_{i}.json"
                path.write_text(json.dumps(dict(columns=COLUMNS, samples=rows)))
            self.assertEqual(result()["checks"][6]["status"], archive.OK)
            rows[-10][3] += 10
            rows[-4][3] += 10
            path.write_text(json.dumps(dict(columns=COLUMNS, samples=rows)))
            self.assertEqual(result()["exit"], 1)
            with self.assertRaises(FileExistsError):
                archive.save(logs, {}, "")
            with self.assertRaises(ValueError):
                archive.save(archive.ROOT/"docs/bad", {}, "")

    def test_protected_and_tracking(self):
        for i, name in enumerate(["logs/e3.json", "teach_recording.json", "firmware/app/a",
                                  "experiments/E0/x", "logs/committed.json"]):
            replies = ["logs/.gitkeep\n", "", "", "", ""]
            replies[i] += name
            with patch("subprocess.check_output", side_effect=replies), self.assertRaises(ValueError):
                archive.repository(archive.ROOT)
