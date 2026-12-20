from pathlib import Path
import tempfile
import unittest

from tools import check_docs as docs


class Docs(unittest.TestCase):
    def test_scan(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root/"docs").mkdir()
            (root/"docs/a.md").write_text("# 使用 说明\nE0-123", encoding="utf8")
            (root/"docs/Codex_local.md").write_text("[x](missing)")
            (root/"README.md").write_text("[正常](docs/a.md#使用-说明) [错](docs/a.md#缺) "
                                          "![图](gone.png) E4-20261220T123456-abcd1234", encoding="utf8")
            errors = docs.scan(root)
            self.assertEqual(len(errors), 4, errors)
            self.assertTrue(any("锚点" in x for x in errors))
            self.assertTrue(any("断链" in x for x in errors))
            (root/"experiments/E0/E0-123").mkdir(parents=True)
            self.assertEqual(len(docs.scan(root)), 3)

    def test_compare(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            out = root/"out"
            out.mkdir()
            (root/"a").write_bytes(b"1\n")
            (out/"a").write_bytes(b"1\n")
            self.assertEqual(docs.compare(root, out, ["a"]), [])
            (root/"a").write_bytes(b"1\r\n")
            self.assertTrue(docs.compare(root, out, ["a"]))

    def test_repo(self):
        self.assertEqual(docs.check(), [])
