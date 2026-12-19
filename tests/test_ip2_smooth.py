import unittest,copy,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from unittest.mock import patch
import board_flow as b
import numpy as np
from test_twin_teach import make_bridge

def track(values,j=0):
    return [[i*160,[1500+x if k==j else 1500 for k in range(6)]] for i,x in enumerate(values)]

class SmoothTests(unittest.TestCase):
    def test_base_hold_reverse(self):
        raw=track([0,0,0,0,20,40,60,80,80,80,60,40,20,0,0,0,0])
        saved=copy.deepcopy(raw)
        pts=b.prepare_smooth(raw)
        self.assertEqual(raw,saved)
        self.assertEqual([x[1][0] for x in pts],[1500,1500,1580,1580,1580,1500,1500])
        self.assertEqual(pts[-1][0],4200)
    def test_jaw(self):
        raw=track([0,0,10,22,41,41,41,80,80],5)
        self.assertEqual(b.prepare_smooth(raw),b.prepare(raw))
    def test_bounds(self):
        rng=np.random.default_rng(17)
        for _ in range(20):
            raw=track([0]*40)
            for r,v in zip(raw,np.cumsum(rng.integers(-28,40,size=(40,4)),axis=0)):
                r[1][1:5]=(v+1500).tolist()
            old=b.prepare(raw)
            pts=b.prepare_smooth(raw)
            self.assertEqual(pts[0],raw[0])
            self.assertEqual(pts[-1][1],raw[-1][1])
            t,x=map(np.asarray,zip(*pts))
            self.assertTrue((np.abs(np.diff(x,axis=0))<=np.diff(t)[:,None]*b.motion.RATE/1000+1e-5).all())
            if len(pts)==len(old):
                self.assertLessEqual(np.abs(x-np.array([p[1] for p in old])).max(),3)
    def test_guard(self):
        br,s=make_bridge(dict.fromkeys(range(6),1500))
        br.last_recording=track([0,25,75],1)
        br._query=lambda *args,**kw:b'@IPV1!'
        br._start_playback(.5,True,True)
        self.assertFalse(s.playing)
        self.assertFalse(br.device.frames)
    def test_stable_home(self):
        br,s=make_bridge(dict.fromkeys(range(6),1500))
        br.corrections[1]=dict(target=1500,due=1,attempts=0,home=True,samples=[],sample_time=-1.)
        def poll(t,p):
            with patch('twin_server.time.monotonic',return_value=t):
                br._store_pulse(1,p)
                s.ok[1]=True
                br._service_corrections()
        poll(1.1,1509);poll(1.1,1509);poll(1.2,1509)
        self.assertFalse(br.device.frames)
        poll(1.3,1509)
        self.assertEqual([f for f in br.device.frames if b'PRAD' not in f],[b'#001P1491T0180!'])
        poll(1.8,1506);poll(1.9,1506);poll(2,1506)
        self.assertEqual(br.device.frames[-1],b'#001P1485T0180!')
        poll(2.5,1506);poll(2.6,1506);poll(2.7,1506)
        self.assertNotIn(1,br.corrections)
        self.assertEqual(len([f for f in br.device.frames if b'PRAD' not in f]),2)
    def test_no_escalation(self):
        br,s=make_bridge(dict.fromkeys(range(6),1500))
        br.corrections[2]=dict(target=1500,due=1,attempts=1,home=True,samples=[],sample_time=-1.,previous_error=-11,offset=-11)
        s.ok[2]=True
        for t in [1.1,1.2,1.3]:
            with patch('twin_server.time.monotonic',return_value=t):
                br._store_pulse(2,1511)
                br._service_corrections()
        self.assertNotIn(2,br.corrections)
        self.assertFalse(br.device.frames)
    def test_end(self):
        br,s=make_bridge(dict.fromkeys(range(6),1500))
        br.playback={'phase':'finish','firmware':True,'t0':0.,'measured':[],'checks':[],'points':track([0,5],1)}
        s.playing=True
        for i,p in enumerate([1505,1512,1506]):
            br.device.pulses[1]=p
            with patch('twin_server.time.monotonic',return_value=.2*(i+1)):
                for _ in range(7):br._service_playback()
        self.assertFalse(s.playing)
        self.assertIn('001=+1',s.last_endpoint)
        self.assertEqual(len(br.device.frames),18)
        self.assertFalse(any(b'T' in f for f in br.device.frames))

