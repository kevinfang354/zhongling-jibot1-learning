import unittest,sys,tempfile,json
from unittest.mock import patch
from pathlib import Path
from copy import deepcopy
from test_twin_teach import make_bridge
from experiments import servo_lab as lab
import numpy as np

class Lab(unittest.TestCase):
    def setUp(self):
        self.raw=json.loads((Path(__file__).resolve().parents[1]/'servo_fixture99.json').read_text(encoding='utf8'))['points']
        tmp=tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        m=patch.object(lab,'ROOT',Path(tmp.name))
        m.start(); self.addCleanup(m.stop)
    def test_plan(self):
        raw=deepcopy(self.raw)
        pts,a=lab.plan(raw,'A')
        def other(events):return [(t,j,p,d) for t,g in events for j,p,d in g if j!=2]
        for off in range(0,-13,-1):
            y,b=lab.plan(raw,'C' if off else 'B',off)
            self.assertEqual(pts,y)
            self.assertEqual(other(a),other(b))
            cmds=[(t,p,d) for t,g in b for j,p,d in g if j==2]
            self.assertEqual(len(cmds),15)
            self.assertEqual(cmds[-1][1],1685+off)
            self.assertTrue(all(t+d<=t1 for (t,p,d),(t1,p1,d1) in zip(cmds,cmds[1:])))
        self.assertEqual(self.raw,raw)
        for m,x in [('B',1),('C',-13),('C',2),('X',0),('A',-1)]:
            self.assertRaises(ValueError,lab.plan,raw,m,x)
        raw[24][1][3]+=1
        self.assertFalse(lab.status(raw)['ready'])
        self.assertRaises(ValueError,lab.plan,raw,'B')
    def test_learning(self):
        def row(md,err,off=0):return dict(mode=md,errors=[0,0,err,0,0,0],offset=off,reason='')
        a,b=row('A',24),row('B',23)
        for seq,val in [([a],0),([b],0),([a,b],-4),([a,row('B',12)],0),
                        ([a,b,row('C',19,-4)],-8),([a,b,row('C',25,-4)],0),
                        ([a,b,row('C',-8,-4)],0),([a,b,row('C',8,-12)],0)]:
            self.assertEqual(lab.advise(seq)[0],val)
        b['reason']='不稳定'
        self.assertEqual(lab.advise([a,b])[0],0)

    def test_d_plan(self):
        raw=deepcopy(self.raw)
        a,old=lab.plan(raw,'C',-8)
        p,ev=lab.plan(raw,'D',-8)
        self.assertEqual(a,p)
        self.assertEqual(raw,self.raw)
        untouched=lambda e:[(t,j,b,d) for t,g in e for j,b,d in g if j!=2 or not 12172<=t<17020]
        self.assertEqual(untouched(old),untouched(ev))
        def curve(e):
            tr=[(t,b,d) for t,g in e for j,b,d in g if j==2 and 12172<=t<17020]
            for (t,b,d),(t2,b2,d2) in zip(tr,tr[1:]):
                self.assertEqual(t+d,t2)
            self.assertTrue(all(120<=d<=1350 for t,b,d in tr))
            return np.interp(np.arange(12172,17021),[tr[0][0]]+[t+d for t,b,d in tr],[1988]+[b for t,b,d in tr])
        self.assertLessEqual(max(abs(curve(old)-curve(ev))),4.)
        self.assertEqual(sum(j==2 for t,g in ev for j,b,d in g),14)
        for val in [-12,-4,0,8]:
            self.assertRaises(ValueError,lab.plan,raw,'D',val)
        raw[1][1][2]+=1
        self.assertRaises(ValueError,lab.plan,raw,'D',-8)
    def test_gap(self):
        samples=[[i,'read',2,1820,None] for i in [14000,14060,14120,14180,14240]]
        self.assertGreater(lab.metrics(self.raw,samples)['stall_ms'],0)
        samples[2][3]=None
        self.assertEqual(lab.metrics(self.raw,samples)['stall_ms'],0)
        self.assertGreater(lab.metrics(self.raw,samples)['max_gap'],400)
    def bridge(self):
        b,s=make_bridge(dict(enumerate(self.raw[0][1])))
        b.trial_lab=lab
        s.port='COM13'
        b.last_recording=self.raw
        b._probe_ip=lambda:2
        return b,s
    def test_reject(self):
        b,s=self.bridge()
        for trial in [('C',-4,''),('B',0,'stale')]:
            b._start_playback(.5,native=True,trial=trial)
            self.assertFalse(s.playing)
        s.port='COM9'
        b._start_playback(.5,native=True,trial=('A',0,''))
        self.assertFalse(s.playing)
        self.assertFalse(b.device.frames)
    def test_feedback_stop(self):
        b,s=self.bridge()
        b._start_playback(.5,native=True,trial=('B',0,''))
        pb=b.playback
        pb.update(phase='native',epoch=0.,quiet=0.,sent=0,axis_miss=[0]*6,until=26.)
        b._native_tick(pb,.61)
        self.assertFalse(s.playing)
        self.assertEqual(b.device.frames,[b'$DST!'])
        self.assertEqual(lab.history(),[])
    def test_experiment(self):
        pts,_=lab.plan(self.raw,'A')
        for mode,off in [('A',0),('B',0),('C',-4),('C',-8),('R',-8),('D',-8)]:
            b,s=self.bridge()
            rows=lab.history()
            version=rows[-1]['id'] if rows else ''
            if mode=='D':
                self.assertEqual(lab.status(self.raw)['phase_d'],-8)
                self.assertEqual(rows[-1]['repeat_of'],rows[-2]['id'])
            else:
                b._start_playback(.5,native=True,trial=('D',-8,version))
                self.assertFalse(s.playing)
            if mode=='R':
                status=lab.status(self.raw)
                self.assertEqual((status['offset'],status['repeat']),(-12,-8))
                for invalid in [('R',-12,version),('R',-8,'stale'),('R',0,version)]:
                    b._start_playback(.5,native=True,trial=invalid)
                    self.assertFalse(s.playing)
                    self.assertFalse(b.device.frames)
            with patch('twin_server.time.monotonic',return_value=0.) as tick,patch('twin_server.time.sleep'):
                b._start_playback(.5,native=True,trial=(mode,off,version))
                self.assertTrue(s.playing)
                for ms in range(0,33000,8):
                    tick.return_value=ms/1000
                    pb=b.playback
                    if pb['phase']=='native':
                        x=ms-pb['epoch']*1000-30
                        b.device.pulses[2]=round(np.interp(x,[p[0] for p in pts],[p[1][2] for p in pts]))+24+off
                    if pb['phase']=='finish': b.device.pulses[2]=1685+24+off
                    b._poll_cycle()
                    if not s.playing: break
            self.assertFalse(s.playing)
            self.assertEqual(len(lab.history()),len(rows)+1,str(s.log)[-500:])
            self.assertEqual(lab.history()[-1]['errors'][2],24+off)
            self.assertEqual(lab.history()[-1]['reason'],'')
        self.assertEqual(lab.status(self.raw)['offset'],0)
        self.assertEqual(lab.status(self.raw)['phase_d'],0)
        self.assertEqual(lab.history()[-1]['mode'],'D')
        self.assertTrue(lab.status(self.raw)['restore_c'])
        self.assertEqual(lab.status(self.raw)['repeat'],-8)
        self.assertIn('sensitivity_ms', lab.history()[-1])
        self.assertEqual(lab.repeat_offset([dict(lab.history()[-1],reason='数据不稳')]),0)

