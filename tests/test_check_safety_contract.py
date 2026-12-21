import unittest
from tools import check_safety_contract as safety


class Safety(unittest.TestCase):
    def test_repository(self):
        checks = safety.audit()
        self.assertEqual({k: v for k, v in checks.items() if v != "一致"}, {})

    def test_relaxed_missing_and_bypassed(self):
        base = "LIMIT = 300\ndef guard(ms):\n    if ms < LIMIT: raise ValueError()"
        def status(source):
            return dict(safety.compare(source, base, {"底座": "LIMIT guard"}))["底座"]
        self.assertEqual(status(base+"  # comment"), "一致")
        self.assertIn("未找到实现", status("LIMIT = 300"))
        for change in (base.replace("300", "299"), base.replace("<", ">"), base+"\nLIMIT -= 1",
                       base.replace("if ms", "return\n    if ms"), base+"\ndef guard(ms): pass"):
            self.assertIn("复审", status(change))
