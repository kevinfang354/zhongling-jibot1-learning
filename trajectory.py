"""Trajectory loading, resampling, MuJoCo pre-check and export.

A trajectory is six CAD joint angles in degrees over time, in the
``jibot1.joint-trajectory.v1`` format that the live-tuning GUI already reads and writes.
"""

from dataclasses import dataclass, replace
import json
from pathlib import Path

import mujoco
import numpy as np

import jibot_lab  # noqa: F401  (puts LAB on sys.path)
from live_grasp import GRASP_SETTINGS, GraspRun
from live_scene import CadScene
from live_trials import AXIS_ORDER, PATH_FORMAT, load_trajectory

JAW_PROXIES = ("proxy_jaw_l", "proxy_jaw_r")
OBSTACLE_GEOM = "trial_obstacle"
SETTLE_STEPS = 80


@dataclass(frozen=True)
class ContactPolicy:
    """Which MuJoCo contacts are expected rather than a collision.

    With grasp=True the jaws may touch the obstacle, because that is the point of a
    grasp. Every other contact, including a jaw on the table, is still a collision.
    """

    grasp: bool = False

    def allows(self, pair):
        if not self.grasp:
            return False
        return set(pair.split("/")) <= {*JAW_PROXIES, OBSTACLE_GEOM}


@dataclass(frozen=True)
class SimReport:
    contacts: tuple
    allowed: tuple
    tip_path_mm: tuple
    min_tip_z_mm: float
    simulated_s: float

    @property
    def collided(self):
        return bool(self.contacts)


def load(path, ranges):
    """Read a trajectory JSON or a GUI-recorded trial JSONL."""
    return load_trajectory(path, ranges)


def interpolate(times, targets, t):
    index = int(np.searchsorted(times, t, side="right")) - 1
    if index >= len(times) - 1:
        return targets[-1]
    if index < 0:
        return targets[0]
    span = times[index + 1] - times[index]
    u = 0.0 if span <= 0 else (t - times[index]) / span
    return targets[index] + u * (targets[index + 1] - targets[index])


def resample(times, targets, max_step_deg):
    """Insert waypoints so no joint changes more than max_step_deg in one move."""
    out_t, out_q = [float(times[0])], [np.asarray(targets[0], dtype=float)]
    for i in range(1, len(times)):
        start_t, start_q = out_t[-1], out_q[-1]
        end_q = np.asarray(targets[i], dtype=float)
        delta = float(np.abs(end_q - start_q).max())
        count = max(1, int(np.ceil(delta / max_step_deg - 1e-9)))
        for k in range(1, count + 1):
            u = k / count
            out_t.append(start_t + (float(times[i]) - start_t) * u)
            out_q.append(start_q + (end_q - start_q) * u)
    return np.asarray(out_t), np.asarray(out_q)


def hold(scene, angles):
    """Put the scene at a six-axis pose with the jaw linkage settled."""
    scene.reset(angles)
    for _ in range(SETTLE_STEPS):
        mujoco.mj_step(scene.model, scene.data)


def tip_at(scene, angles):
    hold(scene, angles)
    return scene.tip_mm()


def _collect(scene, blocked, allowed, policy):
    for pair in scene.contacts():
        (allowed if policy.allows(pair) else blocked).add(pair)


def simulate(scene, times, targets, policy=ContactPolicy()):
    """Run the trajectory in MuJoCo from its first pose and report contacts."""
    times = np.asarray(times, dtype=float)
    targets = np.asarray(targets, dtype=float)
    hold(scene, targets[0])
    blocked, allowed = set(), set()
    _collect(scene, blocked, allowed, policy)
    dt = scene.model.opt.timestep
    steps = max(1, int(round((times[-1] - times[0]) / dt)))
    every = max(1, int(round(0.02 / dt)))
    path = [scene.tip_mm()]
    for step in range(1, steps + 1):
        scene.set_targets(interpolate(times, targets, times[0] + step * dt))
        mujoco.mj_step(scene.model, scene.data)
        _collect(scene, blocked, allowed, policy)
        if step % every == 0 or step == steps:
            path.append(scene.tip_mm())
    return SimReport(tuple(sorted(blocked)), tuple(sorted(allowed)), tuple(path),
                     min(point[2] for point in path), steps * dt)


def segment_report(scene, start, end, policy=ContactPolicy(), duration=0.4):
    """Pre-check one move from a measured pose to a waypoint."""
    return simulate(scene, np.array([0.0, duration]),
                    np.array([np.asarray(start, dtype=float), np.asarray(end, dtype=float)]), policy)


def plan_grasp(box_x_mm, box_y_mm, side_mm, height_mm=30.0, table_z_mm=0.0):
    """Plan the sim grasp demo for a block and return its scene settings and joint path."""
    settings = replace(GRASP_SETTINGS, box_x_mm=float(box_x_mm), box_y_mm=float(box_y_mm),
                       box_side_mm=float(side_mm), box_depth_mm=float(side_mm),
                       box_height_mm=float(height_mm), table_z_mm=float(table_z_mm))
    run = GraspRun(CadScene(settings, movable_block=True))
    return settings, np.asarray(run.times, dtype=float), np.asarray(run.targets, dtype=float)


def write_trajectory(path, times, targets, note=""):
    payload = {
        "format": PATH_FORMAT,
        "axis_order": AXIS_ORDER,
        "note": note,
        "samples": [{"t": round(float(t), 4), "target_deg": [round(float(v), 4) for v in angles]}
                    for t, angles in zip(times, targets)],
    }
    Path(path).write_text(json.dumps(payload, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
