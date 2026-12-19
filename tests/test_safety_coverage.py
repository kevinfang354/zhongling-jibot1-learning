import unittest
from unittest.mock import Mock, patch
from test_twin_teach import make_bridge
import board_flow
import teach_motion
import native_replay
import hold_guard
from test_hold_guard import LOW, REF


class Coverage(unittest.TestCase):
    def setUp(self):
        self.bridge, self.state = make_bridge(dict(enumerate(REF)))
        self.bridge.vision = Mock()
        self.track = [[0, REF], [400, LOW]]

    def test_no_plan_or_upload(self):
        with patch.object(hold_guard, "FLOOR_GUARD", True):
            for fn in (teach_motion.plan, teach_motion.continuous_plan):
                self.assertRaises(ValueError, fn, self.track, 1)
            for fn in (board_flow.prepare, board_flow.prepare_smooth, native_replay.plan):
                self.assertRaises(ValueError, fn, self.track)
            self.assertRaises(ValueError, next, board_flow.packets(self.track))
            self.assertRaises(ValueError, board_flow.check_cubic, self.track)
            self.assertRaises(ValueError, native_replay.check_events, REF,
                              [(0, [(j, LOW[j], 2000) for j in hold_guard.PITCH])])

    def test_post_plan_block_before_approach(self):
        b = self.bridge
        b._probe_ip = lambda: 2
        b.last_recording = [[0, REF], [400, REF]]
        with patch.object(hold_guard, "FLOOR_GUARD", True):
            for planner, mode in [('teach_motion.continuous_plan', {}),
                                  ('board_flow.prepare', dict(firmware=True)),
                                  ('board_flow.prepare_smooth', dict(firmware=True, smooth=True)),
                                  ('native_replay.plan', dict(native=True))]:
                with patch(planner, return_value=(self.track, []) if mode.get('native') else self.track):
                    b._start_playback(**mode)
                self.assertIsNone(b.playback)
        self.assertFalse(b.device.frames)

    def test_home_jog_vision_block(self):
        b = self.bridge
        b._read_all = lambda: dict(enumerate(REF))
        self.state.settings["home_pose"] = LOW
        with patch.object(hold_guard, "FLOOR_GUARD", True):
            b._home()
            self.assertRaises(ValueError, b._start_vision_home)
            b.vision.reviewed_plan.return_value = dict(points=[dict(pulses=LOW)], pregrasp=0)
            self.assertRaises(ValueError, b._start_route_hover, "E4")
            with patch.object(hold_guard, "warning", return_value="净空不足"):
                b._move(2, 1510, 500)
                self.assertRaises(ValueError, b._start_route_release)
        self.assertFalse([f for f in b.device.frames if b"T" in f])

    def test_height_floor_cancelled_allows_low_plan(self):
        self.assertFalse(hold_guard.height_floor_enabled())
        self.assertEqual(hold_guard.warning([REF, LOW]), "")

    def test_unreviewed_trial_unavailable(self):
        self.bridge.last_recording = [[0, REF], [400, REF]]
        self.bridge._start_playback(native=True, trial=("A",0,""))
        self.assertFalse(self.state.playing)
        self.assertFalse(self.bridge.device.frames)
