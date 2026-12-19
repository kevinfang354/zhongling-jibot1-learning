"""只编译本地 C 到虚拟总线，禁止优化掉 compare 中的断言。"""
import ctypes as ct
import json
import unittest

import numpy as np

from firmware.harness.compare import APP, ROOT, board, compile_sim, failures


def elbow(*steps):
    points = [[0, [1500]*6]]
    for dt, dp in steps:
        q = points[-1][1].copy()
        q[2] += dp
        points.append([points[-1][0]+dt, q])
    return points


class Candidate(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not __debug__:
            raise RuntimeError("虚拟总线验证禁止使用 -O")
        cls.ip2 = compile_sim("r2_ip2", APP/"jibot_flow.c")
        cls.old = compile_sim("r2_archive", ROOT/"experiments/firmware002/jibot_flow.c")
        cls.new = compile_sim("r2_candidate", ROOT/"firmware/exp_candidate/jibot_flow.c")
        raw = json.loads((ROOT/"servo_fixture99.json").read_text(encoding="utf8"))["points"]
        cls.track = board.prepare_smooth(raw)

    def test_normal(self):
        original, q = self.ip2.play(self.track, False)
        archived, qa = self.old.play(self.track)
        for merge, ref, samples in [(False, original, q), (True, archived, qa)]:
            events, targets = self.new.play(self.track, merge)
            np.testing.assert_array_equal(events, ref)
            np.testing.assert_array_equal(targets, samples)
            np.testing.assert_array_equal(events[events[:,1]!=2], original[original[:,1]!=2])
            self.assertLessEqual(int(max(abs(targets-q))), 4)
            print("E" if merge else "G", "total", len(events), "002", sum(events[:,1]==2),
                  "max target delta", max(abs(targets-q)))
        self.assertLess(len(archived), len(original))

    def test_short_late(self):
        short = elbow((120, 5))
        for late in (0, 1, 20, 21, 40):
            for sim, merge, limit in [(self.ip2, False, 20), (self.old, True, 0), (self.new, True, 20)]:
                with self.subTest(sim=sim.dll._name, late=late):
                    sim.start(short, merge)
                    sim.dll.tick(late)
                    if late > limit:
                        self.assertEqual((sim.val("stopped"), sim.val("n")), (1, 0))
                        self.assertFalse(sim.dll.Flow_Active())
                        continue
                    end = 120 + (late if sim is self.new else 0)
                    for t in range(late+1, end):
                        sim.dll.tick(t)
                    self.assertTrue(sim.dll.Flow_Active())
                    sim.dll.tick(end)
                    self.assertEqual(sim.send(b"$IPQ!"), b"@IPDONE!")
                    if merge:
                        self.assertEqual(sim.events().tolist(), [[late, 2, 1505, 120]])
                    print("short", sim.dll._name.split("r2_")[-1], late, end, sim.val("n"))

    def test_internal_knot_hold_reversal(self):
        sim = self.new
        points = elbow((120, 5), (120, 5), (120, 0), (120, -5))
        sim.start(points)
        for t in range(1, 502):
            if 121 <= t < 141 or 361 <= t < 381:
                continue
            sim.dll.tick(t)
            if t % 80 == 0:
                self.assertTrue(sim.send(b"$IPQ!").startswith(b"@IPR:"))
        self.assertEqual(sim.send(b"$IPQ!"), b"@IPDONE!")
        self.assertEqual(sim.events().tolist(), [[1, 2, 1510, 240], [381, 2, 1505, 120]])

    def test_faults_and_lease(self):
        sim = self.new
        failures(sim)
        points = elbow((600, 10))
        for fault in ("stop", "other", "lease", "tick", "write", "interrupt", "crc"):
            sim.start(points, corrupt=fault == "crc")
            if fault == "write":
                ct.c_int.in_dll(sim.dll, "fail_tx").value = 1
            sim.dll.tick(20)
            if fault == "lease":
                for t in range(21, 350):
                    sim.dll.tick(t)
                self.assertTrue(sim.dll.Flow_Active())
                sim.dll.tick(350)
            elif fault == "tick":
                sim.dll.tick(81)
            elif fault == "interrupt":
                sim.dll.Flow_Abort()
            elif fault == "stop":
                sim.send(b"$DST!")
            elif fault == "other":
                sim.send(b"$OTHER!")
            self.assertEqual(sim.val("stopped"), int(fault != "crc"), fault)
            self.assertFalse(sim.dll.Flow_Active())
            count = sim.val("n")
            sim.dll.tick(900)
            self.assertEqual(sim.val("n"), count)
            if fault in ("write", "crc"):
                self.assertEqual(count, 0)

    def test_bounds(self):
        sim = self.new
        for dt, axis, target in [(119,2,1501), (120,2,1539), (300,0,1561), (299,0,1501),
                                 (500,2,2501), (500,2,499)]:
            sim.dll.reset_fake()
            self.assertEqual(sim.send(board._checked(b"$IPB002")), b"@IPB!")
            self.assertEqual(sim.send(board._checked(b"$IPD0000000"+b"1500"*6)), b"@IPD000!")
            q = [1500]*6
            q[axis] = target
            body = f"$IPD001{dt:04d}"+"".join(f"{x:04d}" for x in q)
            self.assertEqual(sim.send(board._checked(body.encode())), b"@IPERR!")
            self.assertFalse(sim.dll.Flow_Active())
            self.assertEqual(sim.val("n"), 0)

    def test_rate_at_interior_and_failure_after_write(self):
        # 线性长段中部接近 320 P/s，任何新原生斜坡不得因迟到压缩。
        sim = self.new
        points = elbow(*([(125, 40)]*14))
        self.old.start(points)
        for t in [*range(125), 145]:
            self.old.dll.tick(t)
        self.assertEqual(self.old.val("stopped"), 1)
        sim.start(points)
        for t in range(2000):
            if 125 <= t < 145:
                continue
            sim.dll.tick(t)
            if t % 100 == 50:
                sim.send(b"$IPQ!")
            if not sim.dll.Flow_Active():
                break
        self.assertEqual(sim.send(b"$IPQ!"), b"@IPDONE!")
        ramps = [row for row in sim.events().tolist() if row[3] >= 120]
        self.assertEqual(ramps[0], [145, 2, 1940, 1250])
        print("rate", ramps)
        start_p = 1540
        for ms, _, p, dt in ramps:
            self.assertEqual((p-start_p)*1000, 320*dt)
            start_p = p
        sim.start(elbow((120, 5), (120, -5)))
        sim.dll.tick(0)
        ct.c_int.in_dll(sim.dll, "fail_tx").value = 1
        for t in range(1, 161):
            sim.dll.tick(t)
        self.assertEqual((sim.val("stopped"), sim.val("n")), (1, 1))

    def test_mixed_and_repeated_jitter(self):
        rng = np.random.default_rng(20261219)
        for _ in range(20):
            steps = list(zip(rng.integers(180, 451, 12).tolist(), rng.integers(-40, 41, 12).tolist()))
            pts = elbow(*steps)
            expected, q = self.old.play(pts)
            actual, observed = self.new.play(pts)
            np.testing.assert_array_equal(actual, expected)
            np.testing.assert_array_equal(observed, q)
        sim = self.new
        points = elbow((120, 5), (120, -5), (120, 5))
        for _, pose in points:
            pose[1] = pose[2]
        sim.start(points)
        for t in range(421):
            if t % 140 < 20 and t < 420:
                continue
            sim.dll.tick(t)
            if t % 140 == 20:
                self.assertTrue(sim.send(b"$IPQ!").startswith(b"@IPR:"))
        self.assertEqual(sim.send(b"$IPQ!"), b"@IPDONE!")
        events = sim.events()
        self.assertEqual(events[events[:,1]==2].tolist(),
                         [[20,2,1505,120], [160,2,1500,120], [300,2,1505,120]])
        self.assertEqual(events[events[:,1]==1,0].tolist(), [20,60,100,160,200,240,300,340,380])

    def test_loading_and_renewal(self):
        sim = self.new
        frames = list(board.packets(elbow((600, 5))))
        sim.dll.reset_fake()
        self.assertEqual(sim.dll.request(frames[0][0], 1).strip(), b"@IPERR!")
        self.assertEqual(sim.send(frames[0][0]), frames[0][1])
        sim.dll.tick(1199)
        self.assertTrue(sim.dll.Flow_Active())
        sim.send(b"$DST!")
        self.assertEqual(sim.val("stopped"), 1)
        sim.start(elbow((600, 5)))
        for t in range(550):
            sim.dll.tick(t)
            if t == 200:
                self.assertTrue(sim.send(b"$IPQ!").startswith(b"@IPR:"))
        self.assertTrue(sim.dll.Flow_Active())
        sim.dll.tick(550)
        self.assertEqual(sim.val("stopped"), 1)
        self.assertEqual(sim.send(b"$IPQ!"), b"@IPIDLE!")
