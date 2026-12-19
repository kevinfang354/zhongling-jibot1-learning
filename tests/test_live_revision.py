"""Offline regression tests. No access to camera or serial devices."""
import sys
import math
import time
import unittest
import tempfile
from pathlib import Path

import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import twin_server as app
from board_recovery import recover_board,check_board
from chessboard import Chessboard
from test_vision_plan import calibration_file,FakeSerial,FakeVision
import route_template as routes


def camera_fixture():
    # Synthetic sensor array for regression only, with a 35 px occlusion.
    image=np.full((480,640,3),226,np.uint8)
    y,x=np.indices((288,216))
    image[100:388,150:366]=np.where(((x//24+y//24)%2)[...,None],235,25)
    image[219:254,224:259]=(0,220,245)
    return image


class LiveRevision(unittest.TestCase):
    def setUp(self):
        tmp=tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root=Path(tmp.name)
        calibration_file(tmp.name)
        self.v=app.VisionStation(self.root/'vision_routes.json')
        self.image=camera_fixture()
        self.v._publish_frame(0,self.image)
        self.v.register(9,12,automatic=True)
        for _ in range(5):
            self.v._publish_frame(0,self.image)
    def test_hidden_corners(self):
        self.assertTrue(self.v.verified)
        self.assertEqual(self.v.target['cell'],'D6')
        self.assertTrue(self.v.snapshot()['stable'])
        self.assertLess(math.dist(self.v.board.vertices[0],(150,100)),1.6)
    def test_lattice_shift(self):
        b=self.v.board
        wrong=Chessboard(9,12,tuple((x+24,y) for x,y in b.vertices),b.check_pixel)
        self.assertFalse(check_board(wrong,self.image))
    def test_no_blank_recovery(self):
        with self.assertRaises(ValueError):
            recover_board(np.zeros_like(self.image),9,12)
    def test_legacy_and_partial_lock(self):
        with self.assertRaises(ValueError):self.v.require_placement()
        self.v.anchors_here={'C3','C6','G3'}
        with self.assertRaises(ValueError):self.v.confirm_placement()
        self.v.anchors_here.add('G6')
        self.v.confirm_placement()
        self.v.require_placement()
        self.assertTrue(self.v.can_reuse())
        self.v._clear_board()
        with self.assertRaises(ValueError):self.v.require_placement()
    def test_marker_and_cut(self):
        bridge=app.Bridge(app.SharedState(app.default_settings()),self.v)
        self.v.route_record=True
        self.v.last_sample=(500,time.monotonic())
        self.v.mark_pick()
        bridge.vision_grid_record=("9x12/D6",self.v.board_epoch)
        bridge.state.record_active=True
        bridge.record_points=[[i,[1500+i//10]*6] for i in [0,250,500,750]]
        bridge._finish_recording()
        self.assertEqual(self.v.saved['9x12/D6'][-1][0],500)
    def test_retraction(self):
        p=[1500,2200,2200,850,1500]
        q=[1414,1158,1716,825,1500]
        audit=routes.route_audit([[0,p],[1000,q],[2000,p]],routes._pose(q)[0])
        self.assertTrue(audit['retreat'])
        self.assertEqual(audit['closest_index'],1)
    def test_motion_preview_isolated(self):
        plan={'points':[{'t':0,'pulses':[1400]*5},{'t':600,'pulses':[1500]*5}],'duration_ms':600}
        self.v.route_plan=plan
        self.v.simulation=(0,plan)
        self.v.frame=(8.0,*self.v.frame[1:])
        self.assertEqual(self.v.simulated_pose(3.25,1240),[1450]*5+[1240])
        self.assertIsNone(self.v.simulated_pose(8.1,1240))
    def test_closed_gripper_refuses_descent(self):
        plan={'pregrasp':0,'points':[{'pulses':[1500]*5}]}
        bridge=app.Bridge(app.SharedState(app.default_settings()),FakeVision(plan))
        bridge.device=FakeSerial({**dict.fromkeys(range(5),1500),5:1440})
        with self.assertRaisesRegex(ValueError,"夹爪未确认"):
            bridge._start_route_pick("D6")
        self.assertIsNone(bridge.vision_job)

