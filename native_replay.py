"""Experimental long servo ramps. No I/O, no change to the recorded positions."""
import numpy as np
import hold_guard
import board_flow
import teach_motion

MAX_RAMP_MS = 1350
MAX_DEVIATION = 4  # P at the reference knots, not a bound in task space
BASE_LEAD_MS = 30  # 000 requires a separate frame on this board


def _axis(t, q, axis):
    """Shortest sequence of time-aligned native ramps; retain stops and turns."""
    n = len(t)
    d = np.diff(q)
    keep = [None] * n
    keep[0] = (0, 0., -1)
    for end in range(1, n):
        for start in range(end-1, -1, -1):
            span = t[end]-t[start]
            if start < end-1 and (span > MAX_RAMP_MS or axis == 5):
                break
            if start < end-1 and (d[start] * d[end-1] <= 0):
                break
            error = q[start:end+1] - (q[start] + (q[end]-q[start]) *
                                      (t[start:end+1]-t[start])/span)
            if np.max(np.abs(error)) > MAX_DEVIATION:
                continue
            option = (keep[start][0]+1, keep[start][1]+float(error @ error), start)
            if keep[end] is None or option < keep[end]:
                keep[end] = option
    indices = [n-1]
    while indices[-1]:
        indices.append(keep[indices[-1]][2])
    idx=indices[::-1]
    # Check native velocities and finite-difference acceleration including rests.
    # Servo internal ramp profiles are unknown.
    for seq in (idx, list(range(n))):
        dt = np.diff(t[seq])/1000.
        v = np.pad(np.diff(q[seq])/dt,(1,1))
        mean = (np.r_[0,dt]+np.r_[dt,0])*.5
        if (np.max(np.abs(v)) <= teach_motion.RATE[axis]+1e-6 and
                np.max(np.abs(np.diff(v))/mean) <= teach_motion.ACCEL[axis]+1e-5):
            return [(int(t[i]),int(q[k]),int(t[k]-t[i])) for i,k in zip(seq,seq[1:])
                    if q[i] != q[k]]
    raise ValueError(f"{axis:03d} 长段模式超出限速，已取消")


def plan(recording):
    points = board_flow.prepare_smooth(recording, merge_base=False)
    t,q = map(np.asarray,zip(*points))
    groups = {}
    for axis in range(6):
        for at,p,dt in _axis(t,q[:,axis],axis):
            if not (500<=p<=2500 and (300 if axis==0 else 120)<=dt<=MAX_RAMP_MS):
                raise ValueError(f"{axis:03d} 单段时长或位置不适用长段模式")
            # Shift the whole 001-005 lane by one inter-frame gap only once.
            # Never sleep between two motion commands or squeeze late segments.
            when = at if axis==0 else at+BASE_LEAD_MS
            groups.setdefault(when,[]).append((axis,p,dt))
    events = sorted(groups.items())
    if not events:
        raise ValueError("没有可复现的运动")
    if any(b[0]-a[0] < BASE_LEAD_MS for a,b in zip(events,events[1:])):
        raise ValueError("帧间隔不足，已取消")
    check_events(points[0][1], events)
    return points, events


def check_events(start, events):
    # 各轴长段可以跨过别轴换段点，按时间合并重建实际下发的分段直线。
    lanes = {j: [(0, start[j])] for j in hold_guard.PITCH}
    for at, group in events:
        for j, target, duration in group:
            if j in lanes:
                lane = lanes[j]
                if at < lane[-1][0]:
                    raise ValueError("长段重叠")
                if at > lane[-1][0]:
                    lane.append((at, lane[-1][1]))
                lane.append((at+duration, target))
    t = sorted({at for lane in lanes.values() for at, _ in lane})
    samples = np.column_stack([np.interp(t, *zip(*lane)) for lane in lanes.values()])
    hold_guard.require([1500, *row] for row in samples)


