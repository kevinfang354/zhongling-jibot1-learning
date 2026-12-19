"""Pulse-space planning for ordinary hand-guided replay. No device I/O."""
import math
import axis_calib
import numpy as np

# Conservative initial tuning in P/s and P/s², not measured servo specifications.
RATE = np.array([200., 320., 320., 280., 300., 220.])
ACCEL = np.array([500., 720., 720., 620., 700., 500.])
HOLD = np.array([3, 3, 3, 3, 3, 2])
MAX_FILTER = np.array([4., 4., 4., 4., 4., 0.])


def plan(points, speed, *, calibration=None):
    """Return [time_ms, pulse_list] samples. Preserve the input and both endpoint poses."""
    if len(points) < 2 or not math.isfinite(speed) or not 0.25 <= speed <= 1.5:
        raise ValueError("示教点不足或速度无效")
    t = np.asarray([row[0] for row in points], dtype=float)
    raw = np.asarray([row[1] for row in points], dtype=float)
    dt = np.diff(t)
    if (raw.shape != (len(t), 6) or not np.isfinite(raw).all()
            or not np.isfinite(t).all() or (raw < 500).any() or (raw > 2500).any()
            or (dt <= 0).any() or (dt > 900).any()):
        raise ValueError("示教数据异常或存在超过 900 ms 的采样空档，请重新示教")
    # A time-weighted symmetric filter leaves constant velocity ramps unchanged.
    # Do not anticipate a movement during a hold, or smooth away gripper events.
    poses = raw.copy()
    w = (dt[:-1] / (dt[:-1] + dt[1:]))[:, None]
    chord = raw[:-2] + (raw[2:] - raw[:-2]) * w
    adjust = np.clip(0.5*(chord - raw[1:-1]), -MAX_FILTER, MAX_FILTER)
    moving = ((np.abs(raw[1:-1] - raw[:-2]) > HOLD)
              & (np.abs(raw[1:-1] - raw[2:]) > HOLD))
    poses[1:-1] += np.where(moving, adjust, 0)
    poses = np.rint(poses).astype(int)
    for i in range(1, len(poses)-1):
        hold = ((np.abs(poses[i] - poses[i-1]) <= HOLD)
                & (np.abs(raw[i] - poses[i-1]) <= np.maximum(MAX_FILTER, HOLD)))
        poses[i, hold] = poses[i-1, hold]

    if calibration:
        poses = axis_calib.compensate(poses, calibration)
    return _retime(poses, dt, speed)


def _retime(poses, dt, speed):
    delta = np.diff(poses, axis=0)
    # Same duration for all moving axes. Axis 000 needs at least 300 ms.
    seconds = np.maximum(dt / (1000*speed), np.where(delta[:, 0] != 0, .300, .120))
    seconds = np.maximum(seconds, (np.abs(delta) / RATE).max(axis=1))
    # Stretch adjacent segments together to bound finite differences, including
    # transitions to/from rest. This does not imply a continuous servo acceleration bound.
    for _ in range(20):
        seconds = np.ceil(seconds * 1000) / 1000
        vel = np.pad(delta / seconds[:, None], ((1, 1), (0, 0)))
        interval = (np.r_[0, seconds] + np.r_[seconds, 0]) / 2
        ratio = (np.abs(np.diff(vel, axis=0)) / interval[:, None] / ACCEL).max(axis=1)
        if ratio.max() <= 1.000001:
            break
        seconds *= np.sqrt(np.maximum(1., np.maximum(ratio[:-1], ratio[1:])))
    else:
        raise ValueError("无法在限速内生成平稳轨迹，请重新示教")
    ms = np.rint(seconds * 1000).astype(int)
    if ms.max() > 9999:
        raise ValueError("单段时长超出控制器范围")
    return [[int(at), pose.tolist()] for at, pose in zip(np.r_[0, np.cumsum(ms)], poses)]


def approach_ms(actual, start):
    # Low-speed return to the recorded first pose, using the same duration on all axes.
    ms = math.ceil(1000 * max(abs(a-b)/rate for a, b, rate in zip(actual, start, RATE)))
    if ms > 9999:
        raise ValueError("距示教起点太远，请先安全移近起点")
    return max(1200, ms)



# These are modelling limits for joint-space path simplification, not measurements.
PATH_TOLERANCE = 5.0       # P per axis relative to the filtered path
MAX_SEGMENT_MS = 2500      # same time scale as the standard home command
MAX_PHASE_MS = 240         # bound the timing shift of intermediate poses


def _continuous_indices(t, poses):
    """Keep the fewest synchronized chords that respect the original event order.

    Progress along a chord may change, but all six axes share ONE progress value.
    This prevents independent joint fits from changing the shape of a turn.
    """
    n = len(t)
    step = np.diff(poses, axis=0)
    # No crossing a pause, base or gripper update; don't modify their timing.
    fixed = (step[:, 0] != 0) | (step[:, 5] != 0) | ~(step != 0).any(axis=1)
    count = [n] * n
    cost = [float("inf")] * n
    parent = [0] * n
    count[0] = cost[0] = 0
    for end in range(1, n):
        count[end], cost[end], parent[end] = count[end-1]+1, cost[end-1], end-1
        if fixed[end-1]:
            continue
        for start in range(end-2, -1, -1):
            span = t[end]-t[start]
            if span > MAX_SEGMENT_MS or fixed[start]:
                break
            changes = step[start:end]
            if ((changes.min(axis=0) < 0) & (changes.max(axis=0) > 0)).any():
                break  # never cut across a reversal
            if count[start]+1 > count[end]:
                continue
            d = poses[end]-poses[start]
            mid = poses[start+1:end]-poses[start]
            u = (mid @ d) / float(d @ d)
            offset = np.abs(u * span - (t[start+1:end]-t[start]))
            error = np.abs(mid - u[:, None]*d)
            if (error.max() > PATH_TOLERANCE or offset.max() > MAX_PHASE_MS
                    or offset.max() > span * .20):
                continue
            score = cost[start] + (error**2).sum() + ((offset/50)**2).sum()
            if (count[start]+1, score) < (count[end], cost[end]):
                count[end], cost[end], parent[end] = count[start]+1, score, start
    indices = [n-1]
    while indices[-1]:
        indices.append(parent[indices[-1]])
    return indices[::-1]


def continuous_plan(points, speed, *, calibration=None):
    """Use longer native P/T moves on straight runs; keep turns and event boundaries."""
    dense = plan(points, speed, calibration=calibration)
    t = np.array([row[0] for row in dense], dtype=np.int64)
    poses = np.array([row[1] for row in dense], dtype=np.int64)
    keep = _continuous_indices(t, poses)
    if len(keep) == len(t):
        return dense
    # Merging changes entry/exit velocities. Re-check all transitions without
    # re-filtering the retained poses or shrinking their time budgets.
    return _retime(poses[keep], np.diff(t[keep]), 1.0)

