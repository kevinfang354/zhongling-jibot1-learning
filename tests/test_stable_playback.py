import sys
from pathlib import Path
import unittest
from unittest.mock import patch
import copy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import teach_motion as motion
from test_twin_teach import make_bridge


def sample():
    return [[0,[1500]*6], [120,[1501,1510,1500,1500,1500,1500]],
            [240,[1520,1570,1500,1500,1500,1500]],
            [490,[1520,1610,1500,1500,1500,1470]],
            [600,[1520,1600,1500,1500,1500,1470]]]


class Stable(unittest.TestCase):
    def test_bounded(self):
        p=sample()
        original=copy.deepcopy(p)
        for speed in (.25,.5,1,1.5):
            q=motion.plan(p,speed)
            self.assertEqual(original,p)
            self.assertEqual(q[0],p[0])
            self.assertEqual(q[-1][1],p[-1][1])
            dt=np.diff([r[0] for r in q])/1000
            delta=np.diff([r[1] for r in q],axis=0)
            self.assertTrue((dt[delta[:,0]!=0]>=.3).all())
            v=np.pad(delta/dt[:,None],((1,1),(0,0)))
            self.assertTrue((abs(v)<=motion.RATE+1e-6).all())
            iv=(np.r_[dt,0]+np.r_[0,dt])/2
            self.assertTrue((abs(np.diff(v,axis=0))/iv[:,None]<=motion.ACCEL+1e-3).all())

    def test_reject_bad_track(self):
        for end in [0,901]:
            with self.assertRaises(ValueError):
                motion.plan([[0,[1500]*6],[end,[1501]*6]],1)
        with self.assertRaises(ValueError):
            motion.plan(sample(),float("nan"))

    def begin(self):
        b,s=make_bridge(dict.fromkeys(range(6),1500))
        b.last_recording=sample()
        b._start_playback(.5)
        return b,s

    @staticmethod
    def advance(b):
        b.playback["t0"]=0
        with patch("twin_server.time.monotonic",return_value=.001):
            b._poll_cycle()

    def test_actual_delivery(self):
        b,s=self.begin()
        for _ in range(50):
            if b.playback is None:
                break
            self.advance(b)
        self.assertFalse(s.playing)
        self.assertEqual(list(b.device.pulses.values()),sample()[-1][1])
        frames=[f for f in b.device.frames if b"T" in f]
        self.assertEqual(1,sum(f.startswith(b"#000P") for f in frames))
        self.assertFalse(any(f.startswith((b"#002P",b"#003P",b"#004P")) for f in frames))
        self.assertIn("示教复现完成",s.log[-1]["text"])

    def test_no_burst_on_late_tick(self):
        b,s=self.begin()
        pb=b.playback
        pb.update(phase="move",t0=100.)
        with patch("twin_server.time.monotonic",return_value=100.15):
            b._service_playback()
            b._service_playback()
        self.assertEqual(2,pb["index"])
        self.assertGreaterEqual(pb["t0"],100.15+pb["points"][1][0]/1000)

    def test_bad_start_never_sends_trajectory(self):
        b,s=self.begin()
        b.device.pulses[1]=1750
        b.device.move_offset[1]=90
        for _ in range(16):
            if not b.playback:
                break
            self.advance(b)
        self.assertFalse(s.playing)
        self.assertIn("起点偏差",s.log[-1]["text"])
        self.assertIn(b"$DST!",b.device.frames)
        self.assertEqual(1500,b.device.pulses[0])

    def test_no_base_readback(self):
        b,s=self.begin()
        b.device.bus_busy=True
        self.advance(b)
        self.assertFalse(s.playing)
        self.assertEqual([b"$BUS:000!",b"$DST!"],b.device.frames)

    def test_stale_sample_not_saved(self):
        b,s=make_bridge(dict.fromkeys(range(6),1500))
        b._start_recording()
        b.record_t0-=.25
        b._record_sample()
        self.assertEqual(1,len(b.record_points))

