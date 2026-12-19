from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from tools.check_refs import CHECKLIST, audit, parse, run

INDEX = """以下各条均待人工核验
1. 示例甲，arXiv:1234.12345。
2. 示例乙，IEEE TPAMI。
3. 示例丙，Automatica（待人工核验）。
4. 示例丁，SIAM Journal on Numerical Analysis。
5. 示例戊，arXiv:1234.1234。
"""


class References(unittest.TestCase):
    def test_formats(self):
        entries, errors, unused = audit(INDEX, {"稿.md": "[1] [2–3] [4, 5] [99](link.md)"})
        self.assertEqual(entries[2], (3, "示例丙", "Automatica"))
        self.assertEqual(errors, [])
        self.assertEqual(unused, [])

    def test_defects(self):
        entries, errors, unused = audit("1. 示例甲。\n3. 示例丙，IEEE TPAMI。\n3. 示例丁。",
                                        {"稿.md": "[1] [7, 8] [5–4]"})
        self.assertEqual(len(entries), 3)
        for message in ("标识符", "待人工核验", "不存在", "连续", "重复", "倒序"):
            self.assertIn(message, str(errors))
        self.assertEqual(unused, [3])
        self.assertTrue(parse("1. 示例，arXiv:1234.1234。")[1])

    def test_checklist_preserves_review(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            index, dest = root/"related_work.md", root/CHECKLIST
            index.write_text(INDEX, encoding="utf8")
            entries, errors, unused = run(root)
            self.assertFalse(errors)
            self.assertEqual(len(unused), len(entries))
            text = dest.read_text("utf8")
            self.assertEqual(text.count("| 待核验 |"), len(entries))
            for _, title, venue in entries:
                self.assertIn(title, text)
                self.assertIn(venue, text)
            changed = text.replace("| 待核验 |", "| 复查中 |", 1)
            dest.write_text(changed, encoding="utf8")
            run(root)
            self.assertEqual(dest.read_text("utf8"), changed)
            index.write_text(INDEX.replace("示例甲", "替换项"), encoding="utf8")
            with self.assertRaises(ValueError):
                run(root)
            self.assertEqual(dest.read_text("utf8"), changed)
