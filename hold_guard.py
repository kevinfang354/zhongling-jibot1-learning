"""Read-only pitch monitoring. Model height is NOT a clearance measurement."""
import math
from validate_model import firmware_tip

from safety_params import FLOOR_MM, FLOOR_GUARD, DROP_MM, SPAN_MM
PITCH = (1, 2, 3)


def height_floor_enabled() -> bool:
    return bool(FLOOR_GUARD)


def z(p):
    if any(p[i] is None or not 500 <= p[i] <= 2500 for i in PITCH):
        raise ValueError("肩、肘或腕俯仰回读无效")
    return firmware_tip([1500, p[1], p[2], p[3]])[2]


def warning(path):
    """Sample joint-linear segments at <= 5 P. Not a swept-volume check."""
    last = None
    low = math.inf
    for pose in path:
        height = z(pose)
        low = min(low, height)
        if last is not None:
            n = math.ceil(max(abs(pose[i]-last[i]) for i in PITCH)/5)
            for k in range(1, n):
                p = [1500]+[last[i]+(pose[i]-last[i])*k/n for i in PITCH]
                low = min(low, z(p))
        last = pose
    if last is None:
        return "缺少可检查的路径"
    if FLOOR_GUARD and low < FLOOR_MM:
        return f"模型最低 Z {low:.1f} mm，低于预留值 {FLOOR_MM:g} mm，已拦截。请抬高低点重新示教"
    return ""


def metrics(ref, samples):
    heights = [z(s) for s in samples]
    dz = heights[-1]-z(ref)
    span = max(heights)-min(heights)
    dp = [samples[-1][i]-ref[i] for i in PITCH]
    reason = ""
    if height_floor_enabled() and min(heights) < FLOOR_MM:
        reason = "模型高度不足"
    elif min(heights)-z(ref) < -DROP_MM:
        reason = "模型下偏超限"
    elif span > SPAN_MM or any(max(s[i] for s in samples)-min(s[i] for s in samples)>5 for i in PITCH):
        reason = "姿态仍在变化"
    elif max(map(abs, dp)) > 12:
        reason = "关节偏差较大"
    return dict(dz=round(dz,2), span=round(span,2), dp=dp, reason=reason,
                text=f"模型 ΔZ {dz:+.1f} mm · 波动 {span:.1f} mm · 肩/肘/腕 {dp[0]:+d}/{dp[1]:+d}/{dp[2]:+d} P")


def require(path):
    issue = warning(path)
    if issue:
        raise ValueError(issue)
