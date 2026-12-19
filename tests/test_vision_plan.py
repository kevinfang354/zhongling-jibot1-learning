"""Four-point fit and taught-route translation tests.  No hardware or camera."""

import json
import math
import re
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

BASE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(BASE))

import hold_guard  # noqa: E402
import route_template  # noqa: E402
import twin_server  # noqa: E402
from sparse_board import SparseBoard  # noqa: E402
from twin_vision import route_points  # noqa: E402
from validate_model import firmware_tip  # noqa: E402


class Board:
    columns = 9
    rows = 12


def synthetic_xyz(grid):
    gx, gy = grid
    return [-18.0 * gx + 4.0 * gy + 70.0, 27.0 * gy + 120.0, 0.8 * gy + 12.0]


def synthetic_pitch(grid):
    gx, gy = grid
    return -77.0 + 7.0 * (gy - 2.5) + 0.5 * (gx - 2.5)


def calibration_file(directory, outlier=None, lift=0):
    points = {}
    for cell, grid in (("C3", [2.5, 2.5]), ("G3", [6.5, 2.5]),
                       ("C6", [2.5, 5.5]), ("G6", [6.5, 5.5])):
        xyz = synthetic_xyz(grid)
        xyz[2] += lift
        if outlier == cell:
            xyz = [xyz[0] + 22.0, xyz[1], xyz[2]]
        points[cell] = {"grid": grid, "xyz": xyz, "pitch": synthetic_pitch(grid), "roll": 1496}
    path = Path(directory) / "vision_sparse_calibration.json"
    path.write_text(json.dumps({
        "points": points, "dimensions": [9, 12],
        "confirmed_at": "2026-12-11T12:00:00+08:00",
    }), encoding="utf-8")
    return path


class CalibrationTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()

    def tearDown(self):
        self.temp.cleanup()

    def test_four_points_fit_without_forcing_one_pitch(self):
        sparse = SparseBoard(calibration_file(self.temp.name))
        status = sparse.status(Board())
        self.assertTrue(status["passed"], status["reason"])
        self.assertLessEqual(status["error"], 0.01)
        self.assertLessEqual(status["pitch_error"], 0.01)
        prediction = sparse.predict(Board(), [4.5, 3.5])
        for a, b in zip(prediction["pick"], synthetic_xyz([4.5, 3.5])):
            self.assertAlmostEqual(a, b, places=1)
        self.assertAlmostEqual(prediction["pitch"], synthetic_pitch([4.5, 3.5]), places=1)
        self.assertGreaterEqual(sparse.area_margin([4.5, 3.5]), 0)
        self.assertLess(sparse.area_margin([0.5, 0.5]), -0.55)

    def test_one_bad_point_is_named_for_retake(self):
        sparse = SparseBoard(calibration_file(self.temp.name, outlier="C3"))
        status = sparse.status(Board())
        self.assertFalse(status["passed"])
        self.assertIn("C3", status["retake"])


class RouteTranslationTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.make_route(7)

    def make_route(self, lift):
        self.sparse = SparseBoard(calibration_file(self.temp.name, lift=lift))
        self.board = Board()
        self.template_grid = [2.5, 2.5]          # C3
        self.template_pose = self.sparse.predict(self.board, self.template_grid)
        seed = [1404, 2214, 2212, 827, 1494]
        # A near-grasp seed keeps the test solver on the same joint branch as a
        # real taught endpoint.
        solved, error, pitch_error = route_template.solve_pose(
            [1572, 1376, 2164, 1172], self.template_pose["pick"], self.template_pose["pitch"])
        self.assertLess(error, 2.0)
        self.assertLess(pitch_error, 3.0)
        self.final = solved + [1494]
        self.route = []
        for index in range(21):
            ratio = index / 20
            pulses = [round(a + (b - a) * ratio) for a, b in zip(seed[:4], self.final[:4])]
            self.route.append([index * 100, pulses + [1494]])

    def tearDown(self):
        self.temp.cleanup()

    def test_low_original_fixture_blocked_before_preview(self):
        self.make_route(0)
        with patch.object(hold_guard, "FLOOR_GUARD", True):
            for cell, grid in [("C3", self.template_grid), ("E4", [4.5, 3.5])]:
                with self.assertRaisesRegex(ValueError, "模型最低"):
                    route_template.choose_plan({"9x12/C3": self.route}, self.board, self.sparse, cell, grid)

    def test_route_at_its_own_cell_is_reproduced(self):
        plan = route_template.choose_plan(
            {"9x12/C3": self.route}, self.board, self.sparse, "C3", self.template_grid)
        self.assertEqual(plan["template_cell"], "C3")
        final = firmware_tip(plan["points"][-1]["pulses"])
        wanted = firmware_tip(self.final)
        self.assertLess(math.dist(final, wanted), 1.0)
        self.assertLess(plan["max_error_mm"], 2.0)

    def test_route_shifts_to_another_cell_with_a_pre_grasp_split(self):
        target_grid = [4.5, 3.5]
        plan = route_template.choose_plan(
            {"9x12/C3": self.route}, self.board, self.sparse, "E4", target_grid)
        self.assertGreater(plan["pregrasp"], 0)
        self.assertLess(plan["pregrasp"], len(plan["points"]))
        self.assertLess(plan["max_error_mm"], 2.0)
        self.assertLess(plan["max_pitch_error"], 6.0)
        delta = [a - b for a, b in zip(synthetic_xyz(target_grid), synthetic_xyz(self.template_grid))]
        final = firmware_tip(plan["points"][-1]["pulses"])
        wanted = [a + b for a, b in zip(firmware_tip(self.final), delta)]
        self.assertLess(math.dist(final, wanted), 2.0)


class RouteValidationTest(unittest.TestCase):
    def test_normal_route_is_accepted(self):
        points = [
            [0, [1500, 1800, 1900, 900, 1500]],
            [200, [1505, 1780, 1880, 920, 1505]],
            [400, [1510, 1750, 1860, 950, 1510]],
        ]
        cleaned = route_points(points)
        self.assertEqual(len(cleaned), 3)
        self.assertEqual(cleaned[-1][1], [1510, 1750, 1860, 950, 1510])

    def test_pulse_outside_the_servo_range_is_rejected(self):
        with self.assertRaises(ValueError):
            route_points([[0, [1500, 1800, 1900, 900, 1500]],
                          [400, [1500, 1800, 1900, 400, 1500]]])


class FakeSerial:
    """Minimal controller used to read the current pose and record step frames."""

    def __init__(self, pulses):
        self.pulses = dict(pulses)
        self.rx = b""
        self.written = []

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, size):
        chunk, self.rx = self.rx[:size], self.rx[size:]
        return chunk

    def reset_input_buffer(self):
        self.rx = b""

    def write(self, frame):
        self.written.append(frame)
        body = frame.decode("ascii").strip()
        if body.startswith("{") and body.endswith("}"):
            for sub in re.findall(r"#[^!]*!", body[1:-1]):
                self._handle(sub.encode("ascii"))
        else:
            self._handle(frame)
        return len(frame)

    def _handle(self, frame):
        body = frame.decode("ascii").strip()
        match = re.fullmatch(r"#(\d{3})PRAD!", body)
        if match:
            axis = int(match[1])
            self.rx += f"#{axis:03d}P{self.pulses[axis]:04d}!\r\n".encode("ascii")
            return
        match = re.fullmatch(r"\$BUS:000!", body)
        if match:
            raw = f"@000P-P{self.pulses[0]:04d}!".encode("ascii")
            self.rx += (f"@BUS:000:TX=1:RX={len(raw)}:ERR=00:MS=5:"
                        f"HEX={raw.hex().upper()}!\r\n").encode("ascii")
            return
        match = re.fullmatch(r"#(\d{3})P(\d{4})T(\d{4})!", body)
        if match:
            self.pulses[int(match[1])] = int(match[2])
            return
        if body == "$DST!":
            self.rx += b"#255PDST!\r\n"

    def close(self):
        pass


class FakeVision:
    def __init__(self, plan):
        self.plan = plan
        self.tasks = []
        self.marked = None

    def reviewed_plan(self, cell):
        return self.plan

    def reviewed_route_hover(self, cell):
        return self.plan

    def clear_hover(self):
        pass

    def clear_hover_mark(self):
        pass

    def mark_route_hover(self, cell, plan_id):
        self.marked = (cell, plan_id)

    def set_task(self, text, busy=False):
        self.tasks.append((text, busy))


class RouteStepBuilderTest(unittest.TestCase):
    def setUp(self):
        self.state = twin_server.SharedState(twin_server.default_settings())
        self.state.connected = True
        self.bridge = twin_server.Bridge(self.state)
        points = [
            [0, [1500, 1800, 1900, 900, 1496]],
            [100, [1502, 1750, 1880, 910, 1500]],
            [200, [1505, 1700, 1850, 930, 1510]],
            [300, [1510, 1650, 1820, 960, 1530]],
            [400, [1515, 1600, 1800, 990, 1550]],
        ]
        self.plan = {
            "id": "E4:1", "cell": "E4", "points": [
                {"t": t, "pulses": pulses} for t, pulses in points],
            "pregrasp": 2, "start": points[0][1],
        }
        self.bridge.vision = FakeVision(self.plan)
        self.bridge.device = FakeSerial({**dict(enumerate(points[0][1])), 5: 1250})

    def test_hover_opens_moves_to_start_and_stops_at_pre_grasp(self):
        self.bridge.device.pulses = {
            **{axis: pulse + 60 for axis, pulse in enumerate(self.plan["start"])}, 5: 1250,
        }
        self.bridge._start_route_hover("E4")
        steps = list(self.bridge.vision_job["steps"])
        names = [step[0] for step in steps]
        self.assertEqual(names[0], "张开夹爪")
        self.assertIn("回到示范路线起点", names)
        self.assertEqual(names[-1], "沿示范路线接近")
        self.assertTrue(steps[-1][3])
        self.assertEqual(steps[-1][1], dict(enumerate(self.plan["points"][2]["pulses"])))

    def test_pick_descends_closes_and_returns_to_start(self):
        self.bridge.device.pulses = {
            **dict(enumerate(self.plan["points"][2]["pulses"])), 5: 1250,
        }
        self.bridge._start_route_pick("E4")
        steps = list(self.bridge.vision_job["steps"])
        names = [step[0] for step in steps]
        self.assertEqual(names[0], "下降并夹取")
        self.assertIn("夹紧方块", names)
        self.assertIn("沿原路返回", names)
        self.assertEqual(names[-1], "确认回到起点")
        self.assertTrue(steps[-1][3])
        self.assertEqual(steps[-1][1], dict(enumerate(self.plan["start"])))
        close = next(step for step in steps if step[0] == "夹紧方块")
        self.assertFalse(close[3])   # a block stops the jaw short; do not fail on jaw readback


if __name__ == "__main__":
    unittest.main()
