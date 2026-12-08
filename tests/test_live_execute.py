"""Checks for the host-style execution layer: plans, the preview replay and the session.

The Tk window itself is not opened here; run live_execute.py to use it.
"""

import sys
import tempfile
import time
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

TOOL_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOL_DIR))

import jibot_lab  # noqa: E402,F401  (puts LAB on sys.path)
import jibot_simulator  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

import live_execute  # noqa: E402
from arm_link import FakeArm  # noqa: E402
from pick_sequence import (PlacePoint, Step, firmware_joint_pulses, load_profile,  # noqa: E402
                           pick_command_xy)

HOME = dict(enumerate((1500, 2200, 2200, 850, 1500, 1500)))


def fast_profile(**changes):
    """The real grasp_config.json with short moves.

    jaw_open_offset is zeroed because the emulator reports the pulse it was
    commanded, and the host checks the readback against the taught open position.
    """
    return replace(load_profile(), move_time=300, jaw_time=200, jaw_open_offset=0, **changes)


class RejectingArm(FakeArm):
    def write(self, command):
        if command.startswith(b"$KMS:"):
            self.commands.append(command)
            self._schedule(b"@KMS_UNREACHABLE!", 0.01)
            return
        super().write(command)


class RestartingArm(FakeArm):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.sent = False

    def write(self, command):
        super().write(command)
        if not self.sent and command.startswith(b"$KMS:"):
            self.sent = True
            self.inject(b"Jibot1 HAL ready", 0.01)


class SilentHandshakeArm(FakeArm):
    def write(self, command):
        if command == b"$GETA!":
            self.commands.append(command)
            return
        super().write(command)


class PlanTests(unittest.TestCase):
    def test_pick_plan_replays_and_grasps_the_block(self):
        profile = fast_profile()
        steps, used, source_xy, destination_xy, standby = live_execute.build_steps(profile, "D4", "")
        self.assertIsNone(destination_xy)
        self.assertIsNone(standby)
        self.assertEqual(steps[0].frame, b"#005P1240T0200!")
        self.assertTrue(steps[1].frame.startswith(b"$KMS:"))
        preview = live_execute.StepPreview(used, steps, pick_command_xy(used, source_xy), 30)
        rows, ok = preview.replay()
        self.assertTrue(ok)
        self.assertEqual(len(rows), len(steps))
        self.assertIsNotNone(preview.carry_offset)
        self.assertFalse(preview.table_contact_seen)

    def test_place_plan_moves_the_block_and_returns(self):
        profile = fast_profile(place=PlacePoint(0, 200, 40, 80))
        steps, used, _, _, standby = live_execute.build_steps(profile, "D4", "F5")
        self.assertEqual(standby.axes, frozenset(range(4)))
        preview = live_execute.StepPreview(used, steps, pick_command_xy(used, live_execute.resolve_xy(profile, "D4")),
                                           30, "F5")
        rows, ok = preview.replay()
        self.assertTrue(ok)
        self.assertTrue(preview.placed)
        self.assertEqual(preview.pulses[:4].tolist(), list(standby.joint_pulses))

    def test_place_needs_a_configured_place_point(self):
        with self.assertRaises(ValueError) as caught:
            live_execute.build_steps(fast_profile(), "D4", "F5")
        self.assertIn("设置放置点", str(caught.exception))

    def test_unreachable_target_is_refused_by_the_planner(self):
        profile = fast_profile(y_correction=0)
        self.assertIsNone(firmware_joint_pulses(0, 450, profile.hover))
        with self.assertRaises(ValueError) as caught:
            live_execute.build_steps(profile, "0,450", "")
        self.assertIn("超出固件逆解范围", str(caught.exception))

    def test_preview_reports_an_unreachable_step(self):
        step = Step("悬停", b"$KMS:0,450,50,0300!", 300, frozenset(range(4)), verify_arm=True)
        preview = live_execute.StepPreview(fast_profile(), [step], (0.0, 300.0), 30)
        rows, ok = preview.replay()
        self.assertFalse(ok)
        self.assertIn("不可达", rows[-1])

    def test_move_plan_is_three_hover_moves(self):
        profile = fast_profile()
        steps, start, end = live_execute.build_move_steps(profile, "D4", "F5", 50, 2000)
        sx, sy = pick_command_xy(profile, start)
        ex, ey = pick_command_xy(profile, end)
        self.assertEqual([step.frame for step in steps],
                         [f"$KMS:{sx},{sy},50,2000!".encode(), f"$KMS:{ex},{ey},50,2000!".encode(),
                          f"$KMS:{sx},{sy},50,2000!".encode()])
        for step in steps:
            self.assertEqual(step.axes, frozenset(range(4)))
            self.assertTrue(step.verify_arm)
            self.assertIsNone(step.pulse)
        with self.assertRaises(ValueError):
            live_execute.build_move_steps(profile, "D4", "D4", 50, 2000)

    def test_move_preview_hides_the_block(self):
        profile = fast_profile()
        steps, start, end = live_execute.build_move_steps(profile, "D4", "F5", 50, 300)
        preview = live_execute.StepPreview(profile, steps, (0.0, 240.0), 30, show_block=False)
        rows, ok = preview.replay()
        self.assertTrue(ok)
        self.assertEqual(len(rows), 3)
        self.assertLess(preview.data.mocap_pos[preview.block][2], 0)
        self.assertFalse(preview.table_contact_seen)


class SessionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.profile = fast_profile()
        cls.pick_steps = live_execute.build_steps(cls.profile, "D4", "")[0]
        placed = fast_profile(place=PlacePoint(0, 200, 40, 80))
        cls.place_steps, _, _, _, cls.standby = live_execute.build_steps(placed, "D4", "F5")

    def run_session(self, link, steps=None, **kwargs):
        finished = []
        session = live_execute.ExecuteSession(
            link, steps if steps is not None else self.pick_steps,
            on_finish=lambda message, ok: finished.append((message, ok)), **kwargs)
        session.start("emulator", time.monotonic())
        deadline = time.monotonic() + 60
        while session.active and time.monotonic() < deadline:
            session.tick(time.monotonic())
            time.sleep(0.004)
        self.assertFalse(session.active, "session did not finish")
        return session, finished

    def test_pick_runs_to_completion(self):
        link = FakeArm(HOME, lag_s=0.01)
        session, finished = self.run_session(link)
        self.assertEqual(finished, [("坐标动作已发完，请观察实际结果", True)])
        self.assertIsNone(link.device)
        hover = self.pick_steps[1].frame.decode().strip("$KMS:!").split(",")
        self.assertEqual([link.reported(axis) for axis in (1, 2, 3)],
                         list(firmware_joint_pulses(*map(int, hover[:3]))[1:]))
        self.assertEqual(link.reported(5), self.profile.jaw_close)

    def test_move_test_feeds_the_real_pose_back(self):
        link = FakeArm(HOME, lag_s=0.01)
        started, measured = [], []
        steps, _, _ = live_execute.build_move_steps(self.profile, "D4", "F5", 50, 300)
        _, finished = self.run_session(
            link, steps,
            on_start=lambda positions: started.append(positions),
            on_measured=lambda actual, commanded, step: measured.append((actual, commanded, step)))
        self.assertEqual(finished, [("坐标动作已发完，请观察实际结果", True)])
        self.assertEqual(started, [{0: 1500, 1: 2200, 2: 2200, 3: 850}])
        # Two read-backs per move: the arrival check and the stillness check.
        self.assertEqual(len(measured), 6)
        self.assertEqual({step.name for _, _, step in measured},
                         {"移到起点上方", "移到终点上方", "回到起点上方"})
        for actual, commanded, _ in measured:
            for axis in (1, 2, 3):
                self.assertEqual(actual[axis], commanded[axis])
        # The last move returns to the first move's target, and the arm is there.
        self.assertEqual(measured[0][1], measured[-1][1])
        self.assertEqual([link.reported(axis) for axis in (1, 2, 3)],
                         [measured[-1][1][axis] for axis in (1, 2, 3)])

    def test_rejected_step_stops_and_waits_for_the_echo(self):
        link = RejectingArm(HOME, lag_s=0.01)
        _, finished = self.run_session(link)
        message, ok = finished[0]
        self.assertFalse(ok)
        self.assertIn("拒绝", message)
        self.assertIn("已收到停止指令回显", message)
        self.assertIn(b"$DST!", link.commands)
        self.assertIsNone(link.device)

    def test_missing_echo_stops(self):
        link = FakeArm(HOME, lag_s=0.01, echo=False)
        _, finished = self.run_session(link)
        self.assertIn("没有收到完整动作回显", finished[0][0])
        self.assertIn(b"$DST!", link.commands)

    def test_controller_restart_stops(self):
        link = RestartingArm(HOME, lag_s=0.01)
        _, finished = self.run_session(link)
        self.assertIn("主控重新启动", finished[0][0])
        self.assertIn(b"$DST!", link.commands)

    def test_user_stop_resends_until_the_echo(self):
        link = FakeArm(HOME, lag_s=0.01)
        session = live_execute.ExecuteSession(link, self.pick_steps)
        session.start("emulator", time.monotonic())
        deadline = time.monotonic() + 10
        while session.phase != "run" and time.monotonic() < deadline:
            session.tick(time.monotonic())
            time.sleep(0.004)
        self.assertEqual(session.phase, "run")
        session.stop("已发送停止指令", time.monotonic())
        deadline = time.monotonic() + 10
        while session.active and time.monotonic() < deadline:
            session.tick(time.monotonic())
            time.sleep(0.004)
        self.assertEqual(session.status, "已发送停止指令 · 已收到停止指令回显")
        self.assertIn(b"$DST!", link.commands)
        self.assertIsNone(link.device)

    def test_return_to_standby_is_verified(self):
        link = FakeArm(HOME, lag_s=0.01)
        verify = dict(enumerate(self.standby.joint_pulses))
        _, finished = self.run_session(link, self.place_steps, verify_target=verify)
        self.assertTrue(finished[0][0].startswith("已复位到起点"))
        self.assertTrue(finished[0][1])

    def test_handshake_timeout_closes_the_port(self):
        link = SilentHandshakeArm(HOME)
        _, finished = self.run_session(link)
        self.assertEqual(finished, [("未收到 AAA，请检查端口和固件", False)])
        self.assertIsNone(link.device)


class JogTests(unittest.TestCase):
    def jog_link(self, link):
        self.sent, self.results, self.lost = [], [], []
        jog = live_execute.JogLink(link, on_sent=lambda *args: self.sent.append(args),
                                   on_result=lambda *args: self.results.append(args),
                                   on_lost=lambda message: self.lost.append(message))
        jog.connect("emulator", time.monotonic())
        self.wait_ready(jog)
        return jog

    def wait_ready(self, jog, seconds=30):
        deadline = time.monotonic() + seconds
        while not jog.ready and jog.connected and time.monotonic() < deadline:
            jog.tick(time.monotonic())
            time.sleep(0.004)
        self.assertTrue(jog.ready, f"jog not ready: {jog.phase} {jog.status}")

    def test_move_reads_sends_and_confirms(self):
        link = FakeArm(HOME, lag_s=0.01)
        jog = self.jog_link(link)
        self.assertTrue(jog.move(1, 37, 1000, time.monotonic()))
        self.wait_ready(jog)
        self.assertEqual(self.sent, [(1, 2200, 2237)])
        ok, axis, start, target, measured, message = self.results[0]
        self.assertTrue(ok)
        self.assertEqual((axis, start, target, measured), (1, 2200, 2237, 2237))
        self.assertEqual(link.reported(1), 2237)
        self.assertEqual([link.reported(axis) for axis in (0, 2, 3, 4, 5)], [1500, 2200, 850, 1500, 1500])
        self.assertEqual(jog.status, "001：P2200 → P2237，等待回显…")

    def test_base_axis_is_read_through_its_special_packet(self):
        link = FakeArm(HOME, lag_s=0.01, alternate_axis000=True)
        jog = self.jog_link(link)
        self.assertTrue(jog.move(0, -7, 1000, time.monotonic()))
        self.wait_ready(jog)
        ok, axis, start, target, measured, message = self.results[0]
        self.assertTrue(ok)
        self.assertEqual((axis, start, target, measured), (0, 1500, 1493, 1493))
        self.assertIn(b"$BUS:000!", link.commands)
        self.assertIn(0, jog.confirmed)

    def test_target_outside_the_servo_range_is_not_sent(self):
        link = FakeArm(HOME, lag_s=0.01)
        jog = self.jog_link(link)
        jog.move(1, 400, 1000, time.monotonic())
        self.wait_ready(jog)
        ok, _, _, _, measured, message = self.results[0]
        self.assertFalse(ok)
        self.assertIsNone(measured)
        self.assertIn("超出舵机范围", message)
        self.assertEqual(link.reported(1), 2200)
        self.assertFalse([c for c in link.commands if c.startswith(b"#") and b"PRAD" not in c])

    def test_stop_during_a_move_reads_where_the_servo_is(self):
        link = FakeArm(HOME, lag_s=0.01)
        jog = self.jog_link(link)
        jog.move(2, 100, 3000, time.monotonic())
        deadline = time.monotonic() + 10
        while jog.phase != "settle" and time.monotonic() < deadline:
            jog.tick(time.monotonic())
            time.sleep(0.004)
        self.assertEqual(jog.phase, "settle")
        # Let the servo get part of the way, then stop it.
        while link.position(2) < 2230 and time.monotonic() < deadline:
            jog.tick(time.monotonic())
            time.sleep(0.004)
        jog.stop("已发送停止指令", time.monotonic())
        self.wait_ready(jog)
        ok, _, start, target, measured, message = self.results[0]
        self.assertFalse(ok)
        self.assertEqual((start, target), (2200, 2300))
        self.assertTrue(2200 < measured < 2300)
        self.assertIn("已收到停止指令回显", message)
        self.assertIn(b"$DST!", link.commands)

    def test_missing_echo_stops(self):
        link = FakeArm(HOME, lag_s=0.01, echo=False)
        jog = self.jog_link(link)
        jog.move(3, -37, 1000, time.monotonic())
        self.wait_ready(jog)
        self.assertFalse(self.results[0][0])
        self.assertIn("没有收到动作回显", self.results[0][5])
        self.assertIn(b"$DST!", link.commands)

    def test_handshake_timeout_closes_the_port(self):
        link = SilentHandshakeArm(HOME)
        self.lost = []
        jog = live_execute.JogLink(link, on_lost=lambda message: self.lost.append(message))
        jog.connect("emulator", time.monotonic())
        deadline = time.monotonic() + 10
        while jog.connected and time.monotonic() < deadline:
            jog.tick(time.monotonic())
            time.sleep(0.004)
        self.assertFalse(jog.connected)
        self.assertEqual(self.lost, ["未收到 AAA，请检查端口和固件"])

    def test_arm_directions_follow_the_firmware_convention(self):
        """000-003 must move the way jibot_simulator turns pulses into joint angles."""
        profile = fast_profile()
        model = mujoco.MjModel.from_xml_string(jibot_simulator.scene_xml("", 0.03))
        sim = SimpleNamespace(model=model, data=mujoco.MjData(model), profile=profile,
                              carry_offset=None, floor=model.geom("table").id, table_contact=False)

        def angles(pulses):
            jibot_simulator.Simulation.set_pose(sim, pulses)
            return np.rad2deg(sim.data.qpos[:5])

        base = list(profile.default_pose.joint_pulses)
        before = angles(base)
        base[1] += 10
        base[3] += 10
        after = angles(base)
        for axis in (1, 3):
            self.assertEqual(live_execute.DEFAULT_DIRECTION[axis], np.sign(after[axis] - before[axis]))
        base[0] += 10
        base[2] += 10
        after = angles(base)
        for axis in (0, 2):
            self.assertEqual(live_execute.DEFAULT_DIRECTION[axis], np.sign(after[axis] - before[axis]))

    def test_settings_round_trip(self):
        original = live_execute.JOG_SETTINGS
        with tempfile.TemporaryDirectory() as folder:
            live_execute.JOG_SETTINGS = Path(folder) / "jog.json"
            try:
                settings = live_execute.load_jog_settings()
                self.assertEqual(settings["direction"], live_execute.DEFAULT_DIRECTION)
                self.assertAlmostEqual(settings["pulses_per_degree"], 2000 / 270)
                settings["direction"][1] = 1
                settings["pulses_per_degree"] = 8.54
                live_execute.save_jog_settings(settings)
                self.assertEqual(live_execute.load_jog_settings(), settings)
                live_execute.JOG_SETTINGS.write_text("{}", encoding="utf-8")
                self.assertEqual(live_execute.load_jog_settings()["direction"],
                                 live_execute.DEFAULT_DIRECTION)
            finally:
                live_execute.JOG_SETTINGS = original


if __name__ == "__main__":
    unittest.main()
