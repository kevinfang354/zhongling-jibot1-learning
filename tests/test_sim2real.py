"""End-to-end checks of the sim2real pipeline against the protocol emulator.

Run from the tool folder:  python -m unittest discover -s tests -v
"""

import contextlib
import io
import sys
import tempfile
import unittest
from pathlib import Path

TOOL_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOL_DIR))

import jibot_lab  # noqa: E402,F401  (puts LAB on sys.path)
import numpy as np  # noqa: E402

import sim2real  # noqa: E402
import validate_model  # noqa: E402
from arm_link import FakeArm  # noqa: E402
from axis_map import CALIBRATION_FILE, load_axis_map, synthetic_axis_map  # noqa: E402
from joint_mirror import AXES, AxisCalibration  # noqa: E402
from live_scene import CadScene  # noqa: E402
from pick_sequence import firmware_joint_pulses  # noqa: E402
from trajectory import ContactPolicy, load, plan_grasp, resample, simulate, write_trajectory  # noqa: E402

ZERO = {axis: 1500 for axis in AXES}
FAST = sim2real.Options(speed_pulses_per_s=2000, min_move_ms=100, settle_s=0.05, still_s=0.02)
COLLIDING = np.array([0.0, -80.0, 0.0, -80.0, 0.0, 0.0])
DEMO = jibot_lab.LAB / "demo_clearance.json"


class DriftingArm(FakeArm):
    """Pushes axis 002 as soon as the first move is commanded."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.pushed = False

    def write(self, command):
        super().write(command)
        if not self.pushed and motions([command]):
            self.pushed = True
            self.nudge(2, 40)


class RestartingArm(FakeArm):
    """Reports a controller restart as soon as the first move is commanded."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.sent = False

    def write(self, command):
        super().write(command)
        if not self.sent and b"P" in command and b"PRAD" not in command:
            self.sent = True
            self.inject(b"Jibot1 HAL ready", 0.01)


def motions(commands):
    """Motion frames only: position reads also start with '#', so they are excluded."""
    return [command for command in commands
            if command.startswith((b"#", b"{")) and b"PRAD" not in command]


class PipelineTestCase(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene = CadScene()
        cls.demo_t, cls.demo_q = load(DEMO, cls.scene.ranges)

    def runner(self, times, targets, *, link=None, axis_map=None, options=FAST):
        link = link or FakeArm(ZERO, lag_s=0.01)
        axis_map = axis_map or synthetic_axis_map(self.scene.ranges, ZERO)
        runner = sim2real.Sim2Real(link, self.scene, axis_map, times, targets, options,
                                   say=lambda *_: None)
        runner.connect("emulator")
        return runner, link

    def assertStops(self, runner, link, fragment):
        with self.assertRaises(sim2real.Abort) as caught:
            runner.run()
        self.assertIn(fragment, str(caught.exception))
        self.assertIn(b"$DST!", link.commands)
        self.assertIsNone(link.device)


class AxisMapTests(PipelineTestCase):
    def test_project_calibration_loads(self):
        axis_map = load_axis_map(CALIBRATION_FILE, self.scene.ranges)
        self.assertTrue(axis_map.has(4))
        self.assertFalse(axis_map.usable(0))
        self.assertIn("004", "\n".join(axis_map.describe(self.scene.ranges)))

    def test_synthetic_round_trip(self):
        axis_map = synthetic_axis_map(self.scene.ranges, ZERO)
        for axis in AXES:
            lo, hi = axis_map.calibrations[axis].degrees
            for degrees in np.linspace(lo, hi, 7):
                pulse = axis_map.pulse(axis, float(degrees))
                self.assertAlmostEqual(axis_map.degrees_at(axis, pulse), degrees, delta=0.2)
            for pulse in range(axis_map.calibrations[axis].pulses[0],
                               axis_map.calibrations[axis].pulses[1] + 1, 37):
                degrees = axis_map.degrees_at(axis, pulse)
                self.assertLessEqual(abs(axis_map.pulse(axis, degrees) - pulse), 1)

    def test_outside_calibration_is_refused(self):
        axis_map = synthetic_axis_map(self.scene.ranges, ZERO)
        lo, hi = axis_map.calibrations[1].degrees
        with self.assertRaises(ValueError):
            axis_map.pulse(1, hi + 5)
        with self.assertRaises(ValueError):
            axis_map.degrees_at(1, 2490)


class TrajectoryTests(PipelineTestCase):
    def test_resample_limits_step(self):
        times, targets = resample(self.demo_t, self.demo_q, 5.0)
        self.assertGreater(len(times), len(self.demo_t))
        self.assertLessEqual(np.abs(np.diff(targets, axis=0)).max(), 5.0 + 1e-9)
        self.assertTrue(np.all(np.diff(times) >= 0))
        np.testing.assert_allclose(targets[-1], self.demo_q[-1])

    def test_demo_is_collision_free(self):
        report = simulate(self.scene, self.demo_t, self.demo_q)
        self.assertFalse(report.collided)
        self.assertGreater(report.min_tip_z_mm, 0)

    def test_table_contact_is_detected(self):
        report = simulate(self.scene, np.array([0.0, 0.2]),
                          np.array([self.demo_q[-1], COLLIDING]))
        self.assertTrue(report.collided)

    def test_grasp_policy_allows_only_jaw_on_block(self):
        policy = ContactPolicy(grasp=True)
        self.assertTrue(policy.allows("proxy_jaw_l/trial_obstacle"))
        self.assertTrue(policy.allows("trial_obstacle/proxy_jaw_r"))
        self.assertFalse(policy.allows("proxy_jaw_l/table"))
        self.assertFalse(policy.allows("proxy_gripper/trial_obstacle"))
        self.assertFalse(ContactPolicy().allows("proxy_jaw_l/trial_obstacle"))

    def test_grasp_plan_exports_and_reloads(self):
        _, times, targets = plan_grasp(0, 220, 30)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "grasp.json"
            write_trajectory(path, times, targets)
            loaded_t, loaded_q = load(path, self.scene.ranges)
        np.testing.assert_allclose(loaded_t, times, atol=1e-3)
        np.testing.assert_allclose(loaded_q, targets, atol=1e-3)


class ExecutorTests(PipelineTestCase):
    def test_full_run_reaches_every_waypoint(self):
        times, targets = resample(self.demo_t, self.demo_q, 20.0)
        runner, link = self.runner(times, targets)
        summary = runner.run()
        self.assertEqual(summary["waypoints"], len(times))
        # The demo holds its last pose, so the final waypoint sends no command.
        self.assertEqual(summary["moved"], int((np.abs(np.diff(targets, axis=0)).max(axis=1) > 0).sum()))
        self.assertLessEqual(max(summary["worst_pulse_error"].values()), 1)
        self.assertLess(summary["tip_error_mm"]["max"], 0.5)
        axis_map = runner.axis_map
        for axis in runner.moving:
            self.assertLessEqual(abs(link.reported(axis) - axis_map.pulse(axis, float(targets[-1][axis]))), 1)
        self.assertNotIn(b"$DST!", link.commands)

    def test_uncalibrated_axis_blocks_before_any_motion(self):
        only_wrist = load_axis_map(CALIBRATION_FILE, self.scene.ranges)
        runner, link = self.runner(self.demo_t, self.demo_q, axis_map=only_wrist)
        self.assertStops(runner, link, "001")
        self.assertEqual(motions(link.commands), [])

    def test_hold_uncalibrated_moves_only_the_calibrated_axis(self):
        only_wrist = load_axis_map(CALIBRATION_FILE, self.scene.ranges)
        times = np.array([0.0, 0.5, 1.0])
        targets = np.array([[0, -10, 20, -20, 0, 0], [0, -10, 20, -20, 1.5, 0],
                            [0, -10, 20, -20, 2.0, 0]], dtype=float)
        options = sim2real.Options(**{**FAST.__dict__, "hold_uncalibrated": True})
        runner, link = self.runner(times, targets, axis_map=only_wrist, options=options)
        summary = runner.run()
        self.assertEqual(runner.moving, (4,))
        # 1.5° is 13 P away and moves; 2.0° is 4 P further, inside the deadband.
        self.assertEqual(summary["moved"], 1)
        self.assertEqual(link.reported(1), ZERO[1])
        self.assertEqual(link.reported(2), ZERO[2])
        self.assertEqual(link.reported(4), only_wrist.pulse(4, 1.5))
        self.assertLessEqual(abs(link.reported(4) - only_wrist.pulse(4, 2.0)), FAST.deadband_pulses)

    def test_axis000_needs_its_verified_reply(self):
        axis_map = synthetic_axis_map(self.scene.ranges, ZERO)
        unverified = type(axis_map)(axis_map.calibrations, False, axis_map.source)
        times = np.array([0.0, 0.5])
        targets = np.array([[0, 0, 0, 0, 0, 0], [10, 0, 0, 0, 0, 0]], dtype=float)
        runner, link = self.runner(times, targets, axis_map=unverified)
        self.assertStops(runner, link, "特殊回包未验证")
        self.assertEqual(motions(link.commands), [])

    def test_missing_feedback_stops(self):
        runner, link = self.runner(self.demo_t, self.demo_q, link=FakeArm(ZERO, silent_axes={2}))
        self.assertStops(runner, link, "002 未读到位置")

    def test_following_error_stops(self):
        runner, link = self.runner(self.demo_t, self.demo_q,
                                   link=FakeArm(ZERO, offset_pulses={1: 30}))
        self.assertStops(runner, link, "001 未到位")

    def test_stalled_axis_stops(self):
        runner, link = self.runner(self.demo_t, self.demo_q,
                                   link=FakeArm(ZERO, stalled_axes={3}, lag_s=0.01))
        self.assertStops(runner, link, "003 未到位")

    def test_missing_echo_stops(self):
        runner, link = self.runner(self.demo_t, self.demo_q, link=FakeArm(ZERO, echo=False))
        self.assertStops(runner, link, "未在 1.2 s 内收到完整回显")

    def test_held_axis_drift_stops(self):
        times = np.array([0.0, 0.5])
        targets = np.array([[0, 0, 0, 0, 0, 0], [0, -10, 0, 0, 0, 0]], dtype=float)
        runner, link = self.runner(times, targets, link=DriftingArm(ZERO, lag_s=0.01))
        self.assertStops(runner, link, "未下发动作的 002 位置变化超过")

    def test_controller_restart_stops(self):
        runner, link = self.runner(self.demo_t, self.demo_q, link=RestartingArm(ZERO, lag_s=0.01))
        self.assertStops(runner, link, "主控重启")

    def test_collision_precheck_stops_before_any_motion(self):
        times = np.array([0.0, 0.5])
        targets = np.array([self.demo_q[-1], COLLIDING])
        runner, link = self.runner(times, targets)
        self.assertStops(runner, link, "仿真预检发现碰撞")
        self.assertEqual(motions(link.commands), [])

    def test_target_outside_calibration_stops(self):
        narrow = synthetic_axis_map(self.scene.ranges, ZERO, limit=20.0)
        times = np.array([0.0, 0.5])
        targets = np.array([[0, 0, 0, 0, 0, 0], [0, -30, 0, 0, 0, 0]], dtype=float)
        runner, link = self.runner(times, targets, axis_map=narrow)
        self.assertStops(runner, link, "路点 2 的 001：目标须在标定角度")
        self.assertEqual(motions(link.commands), [])

    def test_start_outside_calibration_stops(self):
        runner, link = self.runner(self.demo_t, self.demo_q,
                                   link=FakeArm({**ZERO, 1: 2300}, lag_s=0.01))
        self.assertStops(runner, link, "超出标定范围")
        self.assertEqual(motions(link.commands), [])

    def test_grasp_plan_runs_with_jaw_contact_allowed(self):
        settings, times, targets = plan_grasp(0, 220, 30)
        options = sim2real.Options(**{**FAST.__dict__, "policy": ContactPolicy(grasp=True)})
        runner, link = self.runner(times, targets, options=options)
        summary = runner.run()
        self.assertEqual(summary["moved"], int((np.abs(np.diff(targets, axis=0)).max(axis=1) > 0).sum()))
        # The block sits at X=0, so the base never has to turn.
        self.assertEqual(sorted(runner.moving), [1, 2, 3, 5])
        self.assertLessEqual(max(summary["worst_pulse_error"].values()), 1)


class CommandLineTests(PipelineTestCase):
    def test_dry_run_needs_no_hardware(self):
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            code = sim2real.main(["--trajectory", str(DEMO), "--dry-run"])
        self.assertEqual(code, 0)
        self.assertIn("仿真预检", output.getvalue())

    def test_real_port_requires_confirmation(self):
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            code = sim2real.main(["--trajectory", str(DEMO), "--port", "COM13"])
        self.assertEqual(code, 2)
        self.assertIn("--yes", output.getvalue())

    def test_emulator_run_writes_a_log(self):
        with tempfile.TemporaryDirectory() as folder:
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                code = sim2real.main(["--trajectory", str(DEMO), "--fake", "--speed", "2000",
                                      "--log-dir", folder])
            self.assertEqual(code, 0, output.getvalue())
            logs = list(Path(folder).glob("sim2real_*.jsonl"))
            self.assertEqual(len(logs), 1)
            lines = [line for line in logs[0].read_text(encoding="utf-8").splitlines() if line]
            self.assertIn('"event": "header"', lines[0])
            self.assertIn('"event": "summary"', lines[-1])


class ModelValidationTests(PipelineTestCase):
    def test_firmware_forward_kinematics_inverts_its_ik(self):
        generator = np.random.default_rng(7)
        checked = 0
        while checked < 200:
            x, y, z = generator.uniform([-150, 120, 20], [150, 300, 150])
            pulses = firmware_joint_pulses(float(x), float(y), float(z))
            if pulses is None:
                continue
            tip = validate_model.firmware_tip(pulses)
            # The firmware IK rounds the tool direction to whole degrees and the pulses
            # to integers, so it only reaches a target to within about 2 mm.
            np.testing.assert_allclose(tip, [x, y, z], atol=2.0)
            checked += 1

    def test_compare_recovers_a_constant_offset(self):
        axis_map = load_axis_map(CALIBRATION_FILE, self.scene.ranges)
        samples = []
        for shoulder in (2000, 2100, 2200):
            for elbow in (1600, 1800, 2000):
                pulses = {0: 1500, 1: shoulder, 2: elbow, 3: 1500, 4: 1500, 5: 1500}
                measured = np.add(validate_model.firmware_tip(pulses), [3.0, -4.0, 5.0])
                samples.append({"pulses": pulses, "measured_mm": measured.tolist()})
        report = validate_model.compare(samples, self.scene, axis_map)
        np.testing.assert_allclose(report["firmware"]["offset_mm"], [3.0, -4.0, 5.0], atol=0.01)
        self.assertLess(report["firmware"]["rms_after_mm"], 0.01)


if __name__ == "__main__":
    unittest.main()
