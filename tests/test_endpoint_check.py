import unittest
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import patch
import tempfile,threading,json

import cv2
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import endpoint_check as ec
from chessboard import Chessboard
from sparse_board import SparseBoard
from twin_server import SharedState,default_settings,Bridge

P=[1478,1063,1556,843,1501,1664]


class EndpointTests(unittest.TestCase):
    def setUp(self):
        self.b=Chessboard(9,12,((0,0),(180,0),(180,240),(0,240)),(90,90))
        self.s=SparseBoard(Path(tempfile.gettempdir())/"unused-ep-fit-example.json")
        self.s.dimensions=[9,12]
        self.s.confirmed_at="now"
        self.s.points={str(i):dict(grid=[x,y],xyz=[100-20*x,150+20*y,25],pitch=-70,roll=1500)
                       for i,(x,y) in enumerate([(2,2),(6,2),(2,6),(6,6)])}
        self.ref=dict(track="m",session=[1],vertices=self.b.vertices,auto=True,cal="a",taken=1,
                      size=[180,240],dots=[[65,80],[95,80]],p=P,taught=P)
        self.now=dict(self.ref,dots=[[71,80],[101,80]],p=[1488]+P[1:],complete=2)
        self.im=np.zeros((240,180,3),np.uint8)
        for i in range(9):
            for j in range(12):
                if (i+j)%2:
                    self.im[20*j:20*j+20,20*i:20*i+20]=255
        for p in self.ref["dots"]:
            cv2.circle(self.im,tuple(p),4,(255,0,255),-1)

    def test_markers(self):
        np.testing.assert_allclose(ec.stable_pair([self.im]*3,self.b),self.ref["dots"])
        wrong=self.im.copy()
        cv2.circle(wrong,(130,100),4,(255,0,255),-1)
        self.assertIsNone(ec.stable_pair([self.im,wrong],self.b))
        self.assertIsNone(ec.stable_pair([self.im,np.roll(self.im,7,axis=0)],self.b))

    def test_fusion(self):
        r=ec.compare(self.ref,self.now,self.b,self.s,True)
        self.assertEqual(r['vision_xy'],[-6,0])
        self.assertTrue(r["preview"],r)
        self.assertLess(r["preview"]["delta_p"][0],0)
        self.assertLessEqual(max(map(abs,r["preview"]["delta_p"])),8)
        self.assertLessEqual(np.linalg.norm(r["preview"]["model_step"][:2]),3)
        self.assertLessEqual(abs(r["preview"]["model_step"][2]),.5)
        json.dumps(r)

    def test_hold(self):
        for change in [dict(dots=[[59,80],[89,80]]),dict(p=P),dict(cal="b"),dict(auto=False),
                       dict(complete=None),dict(complete=.5),dict(dots=[[62,80],[111,80]]),
                       dict(p=[1488,1050,1575,830,1501,1664]),dict(dots=[[0,10],[20,10]]),
                       dict(p=P[:-1]+[1600])]:
            self.assertIsNone(ec.compare(self.ref,dict(self.now,**change),self.b,self.s,True)["preview"])
        self.assertIsNone(ec.compare(self.ref,self.now,self.b,self.s,False)["preview"])

    def test_stale_reference(self):
        for change in [dict(track="x"),dict(session=[2]),dict(vertices=np.add(self.b.vertices,3))]:
            self.assertRaises(ValueError,ec.compare,self.ref,dict(self.now,**change),self.b,self.s,True)

    def test_stamps(self):
        rows=[{0:v,.2:v,.4:v} for v in P]
        frames={.1:1,.2:2,.3:3}
        self.assertEqual(ec.stationary(rows,frames)[:3],(.2,0,P))
        self.assertRaises(ValueError,ec.stationary,rows,{.7:1,.8:2,.9:3})
        self.assertRaises(ValueError,ec.stationary,[{.1:1000}]+rows[1:],frames)
        self.assertRaises(ValueError,ec.stationary,[{0:1000,.4:1010}]+rows[1:],frames)

    def test_readonly_round_trip(self):
        state=SharedState(default_settings())
        state.connected=True
        state.handshake="AAA"
        state.port="COM13"
        state.ok=dict.fromkeys(range(6),True)
        bridge=Bridge(state)
        bridge.last_recording=[[0,P],[1000,P]]
        clock=[10.]
        v=SimpleNamespace(board=self.b,verified=True,busy=False,simulation=None,route_record=False,
                          camera=0,thread=None,board_epoch=1,lock=threading.RLock(),placement_ok=True,sparse=self.s)
        def advance(dt):
            clock[0]+=dt
            state.pulse_time=dict.fromkeys(range(6),clock[0])
        v.fresh_frame=lambda:(clock[0],self.im,b"not saved",None)
        check=ec.EndpointCheck()
        with patch.object(ec.time,"monotonic",side_effect=lambda:clock[0]),patch.object(ec.time,"sleep",advance):
            def capture():
                return check.handle(bridge,v,dict(action="capture"))
            state.pulses=dict(enumerate(P))
            shot=capture()
            self.assertTrue(shot['near'])
            check.handle(bridge,v,dict(action="reference",token=shot["token"]))
            self.assertIsNone(check.pending)
            state.pulses=dict(enumerate(self.now['p']))
            state.checked_end=(clock[0],self.now['p'])
            for pt in self.ref['dots']:
                cv2.circle(self.im,tuple(pt),4,(0,0,0),-1)
            for pt in self.now['dots']:
                cv2.circle(self.im,tuple(pt),4,(255,0,255),-1)
            shot=capture()
            self.assertRaises(ValueError,check.handle,bridge,v,dict(action="compare",token="wrong"))
            unconfirmed=check.handle(bridge,v,dict(action="compare",token=shot["token"]))
            self.assertIsNone(unconfirmed["preview"])
            shot=capture()
            r=check.handle(bridge,v,dict(action="compare",token=shot["token"],confirmed=True))
            self.assertEqual(r["px"],[6,0])
            self.assertIsNotNone(r["preview"])
            self.assertFalse(bridge.commands)
            state.playing=True
            self.assertRaises(ValueError,capture)
