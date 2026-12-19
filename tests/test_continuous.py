import sys
from pathlib import Path
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import teach_motion as m


def track(values, axis=1, dt=200):
    return [[i*dt,[1500 if j!=axis else 1500+x for j in range(6)]] for i,x in enumerate(values)]


class ContinuousTests(unittest.TestCase):
    def test_monotone_stroke(self):
        p=track([0,20,40,60,80,100])
        timed=m.plan(p,1)
        self.assertEqual(m.continuous_plan(p,1),[timed[0],timed[-1]])

    def test_pause_and_reverse(self):
        p=track([0,20,40,60,60,60,40,20,0])
        q=m.continuous_plan(p,1)
        self.assertEqual([r[1][1] for r in q],[1500,1560,1560,1560,1500])
        self.assertEqual(q[3][0]-q[1][0],400)
        raw=track([0,25,50,75,50,25,0])
        filtered=m.plan(raw,1)
        back=m.continuous_plan(raw,1)
        self.assertEqual([r[1][1] for r in back],[1500,filtered[3][1][1],1500])
        self.assertLessEqual(abs(back[1][1][1]-1575),4)

    def test_no_shortcut_at_corner(self):
        p=track([0,20,40,40,40])
        p[3][1][2]+=20
        p[4][1][2]+=40
        self.assertIn(m.plan(p,1)[2],m.continuous_plan(p,1))

    def test_protected_base_and_jaw(self):
        for axis in (0,5):
            p=track([0,20,40,60,80,100],axis=axis)
            self.assertEqual(m.continuous_plan(p,1),m.plan(p,1))

    def test_no_long_unbroken_move(self):
        p=track(range(0,160,10),dt=500)
        q=m.continuous_plan(p,1)
        self.assertLessEqual(np.diff([r[0] for r in q]).max(),2500)

    def test_velocity_acceleration_and_event_order(self):
        rng=np.random.default_rng(112)
        for speed in (.5,1.,1.5):
            p=track([0]*50)
            for i,pose in enumerate(np.cumsum(rng.integers(-30,45,(50,4)),axis=0)):
                p[i][1][1:5]=(1500+pose).tolist()
            q=m.continuous_plan(p,speed)
            self.assertEqual(q[0],p[0])
            self.assertEqual(q[-1][1],p[-1][1])
            t,x=map(np.array,zip(*q))
            dt=np.diff(t)/1000.
            vel=np.pad(np.diff(x,axis=0)/dt[:,None],((1,1),(0,0)))
            self.assertTrue((abs(vel)<=m.RATE+.001).all())
            interval=(np.r_[dt,0]+np.r_[0,dt])/2
            self.assertTrue((abs(np.diff(vel,axis=0))/interval[:,None]<=m.ACCEL+.01).all())

