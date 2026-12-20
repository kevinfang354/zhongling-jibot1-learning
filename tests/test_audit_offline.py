"""仅在临时模块中模拟导入副作用。"""
from pathlib import Path
import tempfile
import unittest

from tools import audit_offline as audit


class Offline(unittest.TestCase):
    def test_injections(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            folder = root/"tools"
            folder.mkdir()
            files = {
                "clean": "def f(): return 1",
                "wire": "import serial\nserial.Serial('synthetic')",
                "camera": "import cv2\ncv2.VideoCapture(0)",
                "ports": "from serial.tools.list_ports import comports\ncomports()",
                "write": "open('created.txt', 'w')",
                "literal": "frame = b'#002P1500T0200!'",
                "worker": "import time,threading\nthreading.Thread(target=time.sleep, args=(60,)).start()",
                "bad": "if :",
            }
            for name, src in files.items():
                (folder/(name+".py")).write_text(src)
            result = audit.audit(root)
            self.assertFalse(result["modules"][Path("tools/clean.py")])
            for name in files.keys()-{"clean"}:
                self.assertTrue(any(name+".py" in issue for issue in result["issues"]), result)
            self.assertFalse((root/"created.txt").exists())

    def test_repo(self):
        report = audit.audit()
        self.assertEqual(set(report), {"syntax", "modules", "hits", "issues"})
        self.assertIn(Path("tools/tune_motion.py"), report["modules"])
        self.assertIn("失败与待复核", audit.render(report))
