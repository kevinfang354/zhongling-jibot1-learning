import unittest
from unittest.mock import Mock, patch
import time
import hold_guard as guard
import twin_server as ts

REF = [1498,2208,2209,834,1498,1228]
LOW = [1510,1261,2186,1367,1500,1227]

class Guard(unittest.TestCase):
    def setUp(self):
        self.s = ts.SharedState(ts.default_settings())
        self.b = ts.Bridge(self.s,Mock())
        self.b.device = Mock()
        self.b._send = Mock()
        self.b._send_pose_group = Mock()

    def test_play_block(self):
        self.b.last_recording = [[0, REF], [3000,LOW]]
        with patch.object(guard, "FLOOR_GUARD", True):
            for mode in [{},{"firmware":True},{"native":True},{"firmware":True,"smooth":True}]:
                self.b._start_playback(**mode)
                self.assertIsNone(self.b.playback)
                self.assertIn("模型最低",self.s.log[-1]["text"])
        self.b.device.write.assert_not_called()

    def test_height_floor_cancelled_by_default(self):
        self.assertFalse(guard.FLOOR_GUARD)
        self.assertEqual(guard.warning([REF, LOW]), "")
        self.b.last_recording = [[0, REF], [300, LOW]]
        self.b._start_playback()
        self.assertIsNotNone(self.b.playback)
        check = guard.metrics(REF, [LOW])
        self.assertNotIn("模型高度不足", check["reason"])
        self.assertIn("模型下偏超限", check["reason"])

    def test_hold(self):
        self.b._watch(REF,"悬停")
        for i in (1,2,3):
            self.s.ok[i]=True
            self.b._store_pulse(i,REF[i]-(21 if i==1 else 0))
        self.b._service_hold()
        self.assertLess(self.s.hold_info["dz"],-4)
        self.b.vision.clear_hover_mark.assert_called_once()
        self.b._send.assert_not_called()
        self.b._send_pose_group.assert_not_called()
        self.b.hold["at"]=time.monotonic()-1
        self.s.ok[2]=False
        self.b._service_hold()
        self.assertNotIn("dz",self.s.hold_info)

    def setup_job(self):
        self.b.vision_job={"due":0,"check":(dict(enumerate(REF)), "下降前"),
            "steps":iter([("下降并夹取",dict(enumerate(REF[:5])),200,True),
                          ("夹紧方块",{5:1350},650,False)]),"cell":"E7","open_jaw":REF[5]}
        self.b._read_axis=lambda i: REF[i]
        self.b._read_base=lambda: REF[0]

    def tick(self):
        self.b.vision_job["due"]=0
        self.b._service_vision_pick()

    def test_no_descent_on_drift(self):
        self.setup_job()
        self.tick()
        self.b._read_axis=lambda i: REF[i]-(8 if i==1 else 0)
        self.tick()
        self.b._send_pose_group.assert_not_called()
        self.assertIsNone(self.b.vision_job)

    def test_no_close_on_drop(self):
        self.setup_job()
        for _ in range(2):self.tick()
        self.b._send_pose_group.assert_not_called()
        self.tick()
        self.b._send_pose_group.assert_called_once()
        self.b._read_axis=lambda i: REF[i]+(11 if i==2 else 0)
        self.tick()
        self.assertIsNone(self.b.vision_job)
        self.b._send_pose_group.assert_called_once()

    def test_no_movement_on_lost_feedback(self):
        self.setup_job()
        self.b._read_axis=lambda i: None if i==2 else REF[i]
        self.tick()
        self.b._send_pose_group.assert_not_called()
        self.assertIsNone(self.b.vision_job)

    def test_shifted_board(self):
        self.setup_job()
        self.b.vision_job["grid"]=[4.5,6.5]
        self.b.vision.lock=self.s.lock
        self.b.vision.require_placement.side_effect=ValueError("棋盘移动")
        for _ in range(3):self.tick()
        self.b._send_pose_group.assert_not_called()
        self.assertIsNone(self.b.vision_job)

    def test_nominal(self):
        self.setup_job()
        for _ in range(6):self.tick()
        self.assertEqual(self.b._send_pose_group.call_count,2)
        self.assertEqual(self.b._send_pose_group.call_args.args[0],{5:1350})
        self.assertEqual(guard.warning([REF,REF]),"")
