from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from experiments.analysis import e4
from tools import e4_finalize, e4_mark, rehearse_e4 as rehearsal


class Mark(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.base = Path(tmp.name)

    def make(self, i):
        folder, ok = rehearsal.capture(self.base, rehearsal.Link(i))
        self.assertTrue(ok)
        frames = rehearsal.pictures(folder)
        return folder, [f["image"] for f in frames]

    @staticmethod
    def pick(image, s):
        return [(40, 210), (40, 30), (150, 110+e4.TIMES.index(s))]

    def test_batch(self):
        for i in range(6):
            folder, names = self.make(i)
            before = rehearsal.snapshot(folder)
            review = self.base/f"review{i}"
            with patch("builtins.input", side_effect=["是"]*4+["90"]+["1"]*15):
                target = e4_mark.mark(folder, names, review, picker=self.pick)
            self.assertEqual(len(list(review.glob("*.png"))), 5)
            after = rehearsal.snapshot(folder)
            after.pop(target)
            self.assertEqual(before, after)
            self.assertRaises(FileExistsError, e4_mark.mark, folder, names)
            e4_finalize.finalize(folder, target)
        self.assertTrue(e4.run(self.base)[0])

    def test_invalid(self):
        folder, names = self.make(0)
        before = rehearsal.snapshot(folder)
        for images, answers in [(names[:-1], []), (names[:1]*5, []),
                                (names, ["是"]*3+["否"]), (names, [""]),
                                (names, ["是"]*4+["90", "0"]), (names, ["是"]*4+["90", "-1"])]:
            with patch("builtins.input", side_effect=answers), self.assertRaises(ValueError):
                e4_mark.mark(folder, images, picker=self.pick)
        with patch("builtins.input", side_effect=["是"]*4+["90"]), self.assertRaises(KeyboardInterrupt):
            e4_mark.mark(folder, names, picker=unittest.mock.Mock(side_effect=KeyboardInterrupt))
        self.assertEqual(before, rehearsal.snapshot(folder))
