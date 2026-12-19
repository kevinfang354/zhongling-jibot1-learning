import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from test_twin_teach import make_bridge
from unittest.mock import patch
import unittest
import native_replay as n
import numpy as np
from copy import deepcopy

def example():
    return [[i*150,[1500+j,1500+2*j,1500-j,1500,1500,1500+j]] for i,j in enumerate([0,0,15,30,45,60,60,60,45,30,15,0,0])]

class NativeTests(unittest.TestCase):
    def test_schedule(self):
        raw=example(); saved=deepcopy(raw)
        pts,ev=n.plan(raw)
        self.assertEqual(raw,saved)
        self.assertTrue(all(b[0]-a[0]>=30 for a,b in zip(ev,ev[1:])))
        for at,cmd in ev:
            self.assertTrue(len(cmd)==1 or all(j!=0 for j,p,dt in cmd))
        t,q=map(np.asarray,zip(*pts))
        for j in range(6):
            track=n._axis(t,q[:,j],j)
            p=q[0,j]
            for start,end,dt in track:
                self.assertTrue(120<=dt<=1350)
                ref=(t>=start)&(t<=start+dt)
                self.assertLessEqual(np.max(abs(q[ref,j]-(p+(t[ref]-start)*(end-p)/dt))),4.00001)
                self.assertTrue(np.all(np.diff(q[ref,j])*(end-p)>0))
                p=end
            self.assertEqual(p,q[-1,j])
        self.assertEqual(len(n._axis(t,q[:,0],0)),4)
        self.assertEqual(len(n._axis(t,q[:,5],5)),8)

    def fake(self):
        b,s=make_bridge(dict.fromkeys(range(6),1500))
        b.last_recording=example()
        return b,s

    def test_guard(self):
        b,s=self.fake()
        b._probe_ip=lambda:1
        b._start_playback(.5,native=True)
        self.assertFalse(s.playing)
        self.assertEqual(b.device.frames,[])

    def test_real_flow_mock_io(self):
        b,s=self.fake()
        b._probe_ip=lambda:2
        b.ip_version=2
        with patch('twin_server.time.monotonic',return_value=0.) as t,patch('twin_server.time.sleep'):
            b._start_playback(.5,native=True)
            for ms in range(0,16000,4):
                t.return_value=ms/1000.
                b._poll_cycle()
                if not s.playing:break
        self.assertFalse(s.playing)
        self.assertIn('示教复现完成',s.last_endpoint)
        self.assertTrue(any(sample[1]=='read' for sample in s.native_trace))
        self.assertEqual(sum(sample[1]=='target' for sample in s.native_trace),22)
        self.assertFalse(any(f.startswith(b'$IPG') for f in b.device.frames))
        self.assertTrue(all(not f.startswith(b'{') or b'#000' not in f for f in b.device.written))

    def test_overdue_or_missing_stops(self):
        for mode in ['delay','loss','stop']:
            b,s=self.fake()
            b._probe_ip=lambda:2
            b._start_playback(.5,native=True)
            pb=b.playback
            pb.update(phase='native',epoch=0.,quiet=0.,sent=0,axis_miss=[0]*6)
            if mode=='stop':b._cancel_playback('用户停止')
            elif mode=='delay':b._native_tick(pb,2.)
            else:
                b._read_axis=lambda *a:None
                for _ in range(3):b._native_tick(pb,0.)
            self.assertEqual(b.device.frames,[b'$DST!'])
            self.assertFalse(s.playing)
            self.assertFalse(s.native_active)
            self.assertIn('未取得',s.last_endpoint)


