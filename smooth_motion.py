"""参数化平滑连续复现：去噪路径 + S 曲线时间律 + 非抢占分块下发。

只做离线规划，不打开串口、不发送指令。设计约束来自众灵总线舵机
``#nnnPppppTtttt!`` 的行为：新指令早于上一条结束会打断正在执行的动作，
过短或低于死区的指令容易被吞掉，所以同一轴的相邻指令严格不重叠，
每块时长、速度阶跃与死区都由参数档控制，舵机性能变差时只需降档或整定参数。
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
import json
import math
import sys
from pathlib import Path

import numpy as np

import axis_bias
import hold_guard
from jibot.config import RATE, ACCEL, HOLD, MAX_FILTER

AXES = 6
BASE_LEAD_MS = 30          # 000 单独成帧，排在 001–005 之前，与 native_replay 一致
BASE_MIN_MS = 300          # 000 底座单段最短时长
EDGE_HOLD_MS = 500         # 首尾静止等待上限
STEP_S = 0.002             # 轨迹采样步长
JERK = ACCEL * 4.0         # 基准加加速度 P/s^3，参数档里再缩放
BASE_DEADBAND = np.array([2., 2., 3., 12., 2., 2.])
PARAMS_FILE = Path(__file__).resolve().parent / "smooth_params.json"


@dataclass(frozen=True)
class Tier:
    name: str
    v_scale: float
    a_scale: float
    j_scale: float
    dv_max: float          # 同一块内允许的最大速度变化 P/s（限制块边界的速度阶跃）
    chunk_min_ms: int      # 单块最短时长
    chunk_max_ms: int      # 单块最长时长
    guard_ms: int          # 相邻指令之间预留的空隙；0 表示无缝衔接
    deadband_scale: float
    filter_scale: float
    late_abort_ms: int = 35


TIERS = {
    "standard": Tier("standard", 1.00, 1.00, 1.00, 85., 120, 1200, 0, 1.0, 1.0),
    "degraded": Tier("degraded", 0.70, 0.55, 0.40, 55., 120, 1500, 0, 1.5, 1.25),
    "fragile": Tier("fragile", 0.45, 0.30, 0.20, 35., 150, 2000, 0, 1.75, 1.5),
}


@dataclass(frozen=True)
class SmoothParams:
    tier: str
    v: np.ndarray
    a: np.ndarray
    j: np.ndarray
    deadband: np.ndarray
    filter_p: float
    dv_max: float
    chunk_min_ms: int
    chunk_max_ms: int
    guard_ms: int
    late_abort_ms: int
    hold_merge_ms: int = 350
    min_stroke_p: float = 8.0
    path_smooth_p: float = 10.0
    edge_hold_ms: int = EDGE_HOLD_MS
    fix_tol_p: float = 4.0        # 终点回读误差超过此值才闭环补发
    fix_overdrive: float = 1.0    # 补发超调系数：目标 = target + error×系数；001 肩档位默认 2.0
    fix_max_p: float = 45.0       # 单轴误差超过此值不自动补发，只报告超限
    fix_rounds: int = 2           # 最多补发并复核几轮
    fix_by_axis: dict = field(default_factory=dict)
    robust_p: float = 0.0
    fit_p: float = 0.0
    bias_table: dict | None = None
    bias_gate_p: float = 12.0

    def __post_init__(self):
        if self.bias_table is not None:
            axis_bias.validate(self.bias_table)
        for key in ("robust_p", "fit_p", "bias_gate_p"):
            value = getattr(self, key)
            if not _nonnegative(value):
                raise ValueError(f"平滑参数 {key} 须为有限非负数")


# 2026-12-20 真机调参：肩 001 启动死区约 30–35 P，超调 1.0 不动、2.0 稳定到位
AXIS_FIX_DEFAULTS = {"001": {"fix_overdrive": 2.0}}


def params_for(tier: str = "standard") -> SmoothParams:
    if not isinstance(tier, str) or tier not in TIERS:
        raise ValueError(f"未知平滑参数档：{tier}")
    t = TIERS[tier]
    fix = {"standard": (4.0, 1.0, 2), "degraded": (5.0, 1.0, 3), "fragile": (6.0, 1.0, 3)}[t.name]
    return SmoothParams(
        tier=t.name,
        v=np.asarray(RATE, float) * t.v_scale,
        a=np.asarray(ACCEL, float) * t.a_scale,
        j=np.asarray(JERK, float) * t.j_scale,
        deadband=BASE_DEADBAND * t.deadband_scale,
        filter_p=float(MAX_FILTER[0]) * t.filter_scale,
        dv_max=float(t.dv_max),
        chunk_min_ms=int(t.chunk_min_ms),
        chunk_max_ms=int(t.chunk_max_ms),
        guard_ms=int(t.guard_ms),
        late_abort_ms=int(t.late_abort_ms),
        path_smooth_p=10.0 * float(t.filter_scale),
        fix_tol_p=fix[0], fix_overdrive=fix[1], fix_rounds=fix[2],
        fix_by_axis={axis: dict(values) for axis, values in AXIS_FIX_DEFAULTS.items()},
    )


def _nonnegative(value):
    return type(value) in (int, float) and 0 <= value <= sys.float_info.max


FIX_AXES = (0, 1, 2, 4)
FIX_KEYS = ("fix_tol_p", "fix_overdrive", "fix_max_p", "fix_rounds")


def _validate_fix(values):
    if not isinstance(values, dict) or values.keys() - set(FIX_KEYS):
        raise ValueError("终点补发字段无效")
    for key, value in values.items():
        if (not _nonnegative(value)
                or (key == "fix_rounds" and type(value) is not int)):
            raise ValueError(f"补发参数 {key} 须为有限非负数，轮数须为整数")


def load_params(path: Path | str | None = None, tier: str | None = None) -> SmoothParams:
    """读取 smooth_params.json（可缺省），缺省字段继承所选档位。"""
    saved: dict = {}
    path = Path(path) if path else None
    if path is not None and path.is_file():
        raw = path.read_text(encoding="utf-8")
        saved = json.loads(raw, object_pairs_hook=axis_bias.unique)
        if not isinstance(saved, dict):
            raise ValueError("平滑参数文件须为 JSON 对象")
        if "tier" in saved and (not isinstance(saved["tier"], str) or saved["tier"] not in TIERS):
            raise ValueError("平滑参数 tier 无效")
    overrides = saved.get("fix_by_axis", {})
    if not isinstance(overrides, dict) or overrides.keys() - {f"{a:03d}" for a in FIX_AXES}:
        raise ValueError("终点补发仅支持 000、001、002、004")
    _validate_fix({k: saved[k] for k in FIX_KEYS if k in saved})
    for values in overrides.values():
        _validate_fix(values)
    name = tier or saved.get("tier") or "standard"
    base = params_for(name)
    fields = {k: saved[k] for k in ("robust_p", "fit_p") if k in saved}
    if "bias_table" in saved:
        table = saved["bias_table"]
        fields["bias_table"] = (axis_bias.load(path.parent/table) if isinstance(table, str)
                                else axis_bias.validate(table))
    if "bias_gate_p" in saved:
        value = saved["bias_gate_p"]
        if not _nonnegative(value):
            raise ValueError("平滑参数 bias_gate_p 须为有限非负数")
        fields["bias_gate_p"] = float(value)
    for key in ("v", "a", "j", "deadband"):
        if key in saved:
            values = saved[key]
            if not isinstance(values, list) or len(values) != AXES or not all(map(_nonnegative, values)):
                raise ValueError(f"平滑参数 {key} 须为 6 个非负数")
            fields[key] = np.asarray(values, float)
    for key in ("filter_p", "dv_max", "min_stroke_p", "path_smooth_p", "fix_tol_p", "fix_overdrive", "fix_max_p"):
        if key in saved:
            if not _nonnegative(saved[key]):
                raise ValueError(f"平滑参数 {key} 须为有限非负数")
            fields[key] = float(saved[key])
    for key in ("chunk_min_ms", "chunk_max_ms", "guard_ms", "late_abort_ms",
                "hold_merge_ms", "edge_hold_ms", "fix_rounds"):
        if key in saved:
            if type(saved[key]) is not int or not _nonnegative(saved[key]):
                raise ValueError(f"平滑参数 {key} 须为非负整数")
            fields[key] = saved[key]
    if "tier" in saved and tier is None:
        fields["tier"] = str(saved["tier"])
    merged = {}
    for axis in sorted(set(base.fix_by_axis) | set(overrides)):
        values = {k: v for k, v in base.fix_by_axis.get(axis, {}).items() if k not in fields}
        values.update(overrides.get(axis, {}))
        if values:
            merged[axis] = values
    params = replace(base, fix_by_axis=merged, **fields)
    if any(params.v <= 0) or any(params.a <= 0) or any(params.j <= 0):
        raise ValueError("速度、加速度、加加速度上限须为正")
    if params.chunk_min_ms < 20 or params.chunk_max_ms < params.chunk_min_ms:
        raise ValueError("分块时长参数无效")
    if params.guard_ms < 0 or params.guard_ms >= params.chunk_min_ms:
        raise ValueError("指令空隙参数无效")
    return params


def params_dict(params: SmoothParams) -> dict:
    return {
        **({"bias_table": params.bias_table, "bias_gate_p": params.bias_gate_p}
           if params.bias_table is not None else {}),
        "tier": params.tier, "v": [round(float(x), 2) for x in params.v],
        "a": [round(float(x), 2) for x in params.a],
        "j": [round(float(x), 2) for x in params.j],
        "deadband": [float(x) for x in params.deadband],
        "filter_p": params.filter_p, "dv_max": params.dv_max,
        "chunk_min_ms": params.chunk_min_ms, "chunk_max_ms": params.chunk_max_ms,
        "guard_ms": params.guard_ms, "late_abort_ms": params.late_abort_ms,
        "hold_merge_ms": params.hold_merge_ms, "min_stroke_p": params.min_stroke_p,
        "path_smooth_p": params.path_smooth_p,
        "robust_p": params.robust_p, "fit_p": params.fit_p,
        "edge_hold_ms": params.edge_hold_ms,
        "fix_tol_p": params.fix_tol_p, "fix_overdrive": params.fix_overdrive,
        "fix_by_axis": params.fix_by_axis,
        "fix_max_p": params.fix_max_p, "fix_rounds": params.fix_rounds,
    }


def _check_recording(points) -> tuple[np.ndarray, np.ndarray]:
    if len(points) < 2:
        raise ValueError("示教点不足或速度无效")
    try:
        times, poses = zip(*points, strict=True)
        t = np.asarray(times, dtype=float)
        raw = np.asarray(poses, dtype=float)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError("示教点须含时间和六轴脉冲") from exc
    if t.ndim != 1 or (t < 0).any():
        raise ValueError("示教时间须为非负标量")
    dt = np.diff(t)
    if (raw.shape != (len(t), AXES) or not np.isfinite(raw).all()
            or not np.isfinite(t).all() or (raw < 500).any() or (raw > 2500).any()
            or (dt <= 0).any() or (dt > 900).any()):
        raise ValueError("示教数据异常或存在超过 900 ms 的采样空档，请重新示教")
    hold_guard.require(raw)
    return t, raw


def static_ranges(raw):
    """所有极大静置区间（含两端），缓慢漂移时不同窗口可有交集。"""
    start = 0
    for end, row in enumerate(raw):
        if end == start:
            low = high = row
            continue
        lo, hi = np.minimum(low, row), np.maximum(high, row)
        if (hi - lo <= 2).all():
            low, high = lo, hi
            continue
        if end - start >= 3:
            yield start, end - 1
        # 保留仍能与新点组成静置窗口的后缀，避免漏掉短暂停顿。
        low = high = row
        start = end
        while start:
            lo, hi = np.minimum(low, raw[start-1]), np.maximum(high, raw[start-1])
            if (hi - lo > 2).any():
                break
            low, high = lo, hi
            start -= 1
    if len(raw) - start >= 3:
        yield start, len(raw) - 1


def spike_candidates(t, raw, strokes, threshold, holds):
    """按原始五点窗口的 Theil–Sen 直线残差判定，轴号从 0 起，段号从 1 起。"""
    protected = np.zeros(len(t), dtype=bool)
    for a, b in holds:
        protected[a:b+1] = True
    left, right = np.triu_indices(5, 1)
    for number, (a, b) in enumerate(strokes, 1):
        # 五点中单个离群点只影响十对斜率中的四对。段边向内平移，短段不猜测。
        if b-a+1 < 5:
            continue
        for i in range(a+1, b):
            if protected[i]:
                continue
            start = min(max(i-2, a), b-4)
            q = raw[start:start+5]
            dt = t[start:start+5] - t[i]
            slopes = (q[right] - q[left]) / (dt[right] - dt[left])[:, None]
            slope = np.median(slopes, axis=0)
            baseline = np.median(q - dt[:, None] * slope, axis=0)
            deviation = np.abs(raw[i] - baseline)
            for axis in np.flatnonzero(deviation >= threshold):
                predicted = float(baseline[axis])
                yield dict(stroke=number, index=i, ms=float(t[i]), axis=int(axis),
                           raw=float(raw[i, axis]), baseline=predicted, interp=predicted,
                           deviation_p=float(deviation[axis]))


def _clean_base(t, raw, params):
    """去噪并切分运动段，返回 (times, poses, strokes)。

    strokes 为 (a, b) 结点下标，轨迹从 poses[a] 走到 poses[b]。首尾与静置姿态
    保持，末端细小漂移并入静置段而不改变最终姿态。
    """
    poses = raw.copy()
    dt = np.diff(t)
    static = (np.abs(raw[1:-1] - raw[:-2]) <= HOLD) & (np.abs(raw[1:-1] - raw[2:]) <= HOLD)
    w = (dt[:-1] / (dt[:-1] + dt[1:]))[:, None]
    chord = raw[:-2] + (raw[2:] - raw[:-2]) * w
    limit = np.maximum(params.filter_p, HOLD)
    adjust = np.clip(0.5 * (chord - raw[1:-1]), -limit, limit)
    moving = ((np.abs(raw[1:-1] - raw[:-2]) > HOLD) & (np.abs(raw[1:-1] - raw[2:]) > HOLD))
    poses[1:-1] += np.where(moving, adjust, 0)
    poses = np.rint(poses).astype(int)
    for i in range(1, len(poses) - 1):
        hold = ((np.abs(poses[i] - poses[i - 1]) <= HOLD)
                & (np.abs(raw[i] - poses[i - 1]) <= limit))
        poses[i, hold] = poses[i - 1, hold]
    # 第二遍只动运动段内部，进一步压低手抖产生的逐点噪声。
    second = 0.5 * (0.5 * (poses[:-2] + poses[2:]) - poses[1:-1])
    move_inner = moving & ~static
    poses[1:-1] = np.rint(
        poses[1:-1] + np.where(move_inner, np.clip(second, -1.0, 1.0), 0.0)).astype(int)
    poses[0], poses[-1] = raw[0].astype(int), raw[-1].astype(int)

    moved = np.abs(np.diff(poses, axis=0)).max(axis=1) > 0
    runs: list[tuple[int, int]] = []
    start = None
    for i, flag in enumerate(moved):
        if flag and start is None:
            start = i
        if not flag and start is not None:
            runs.append((start, i))
            start = None
    if start is not None:
        runs.append((start, len(moved)))
    strokes: list[tuple[int, int]] = []
    for a, b in runs:
        if strokes and t[a] - t[strokes[-1][1]] < params.hold_merge_ms:
            strokes[-1] = (strokes[-1][0], b)
        else:
            strokes.append((a, b))
    real: list[tuple[int, int]] = []
    for index, (a, b) in enumerate(strokes):
        travel = float(np.abs(np.diff(poses[a:b + 1], axis=0)).sum())
        if travel < params.min_stroke_p:
            if a == 0:
                poses[:b + 1] = poses[0]
            elif b == len(poses) - 1 and real:
                poses[real[-1][1]:] = poses[-1]
            else:
                poses[a:b + 1] = poses[a - 1]
            continue
        real.append((a, b))
    # 合并后个别结点可能与两端静置姿态相同，裁剪掉首尾重复姿态。
    trimmed: list[tuple[int, int]] = []
    for a, b in real:
        while a < b and np.array_equal(poses[a], poses[a + 1]):
            a += 1
        while b > a and np.array_equal(poses[b], poses[b - 1]):
            b -= 1
        if a < b:
            trimmed.append((a, b))
    return t, poses, trimmed


def _rdp_indices(poses, anchors, tolerance):
    """以六轴欧氏点到有限线段距离为准，在强制保留的结点之间分别简化。"""
    keep = set(anchors)
    stack = list(zip(anchors, anchors[1:]))
    while stack:
        a, b = stack.pop()
        if b <= a+1:
            continue
        chord = poses[b] - poses[a]
        offset = poses[a+1:b] - poses[a]
        length_sq = chord @ chord
        if length_sq:
            u = np.clip((offset @ chord) / length_sq, 0, 1)
            offset = offset - u[:, None] * chord
        distances = np.linalg.norm(offset, axis=1)
        j = int(np.argmax(distances))
        # 闭合往返不能直接压成零行程，否则原轨迹编译器无法规划。
        if distances[j] > tolerance or (not length_sq and distances[j] > 0):
            i = a + 1 + j
            keep.add(i)
            stack.extend([(a, i), (i, b)])
    return sorted(keep)


def prepare_recording(points, params):
    """固定原始切段和静置锚点，供规划与离线导出共用。"""
    t, raw = _check_recording(points)
    _, poses, strokes = _clean_base(t, raw, params)
    if not (params.robust_p or params.fit_p):
        return t, poses, strokes, []
    holds = list(static_ranges(raw))
    protected = np.zeros(len(t), dtype=bool)
    for a, b in holds:
        protected[a:b+1] = True
    marked = [[] for _ in strokes]
    if params.robust_p:
        for hit in spike_candidates(t, raw, strokes, params.robust_p, holds):
            marked[hit["stroke"]-1].append(hit)

    corrected = raw.copy()
    details = []
    for number, ((a, b), hits) in enumerate(zip(strokes, marked), 1):
        indices = {h["index"] for h in hits}
        reason = ""
        if any(i+1 in indices and i+2 in indices for i in indices):
            reason = "连续标记超过 2 点"
        elif len(indices)*10 > (b-a-1)*3:
            reason = "标记超过内部点的 30%"
        changes = []
        if not reason:
            for h in hits:
                value = round(h["baseline"])
                if value != h["raw"]:
                    corrected[h["index"], h["axis"]] = value
                    changes.append(dict(h, replacement=value))
        details.append(dict(stroke=number, start=a, end=b, marked=len(indices),
                            candidates=hits, skipped=reason, changes=changes, before=b-a+1))

    if any(d["changes"] for d in details):
        hold_guard.require(corrected)
        _, filtered, _ = _clean_base(t, corrected, params)
        for d in details:
            if d["changes"]:
                a, b = d["start"], d["end"]
                editable = np.flatnonzero(~protected[a+1:b]) + a+1
                poses[editable] = filtered[editable]

    # 前段即使底座静止，改变段长也会平移后续 000 指令。
    last_base = -1
    if params.fit_p:
        last_base = max((b for a, b in strokes if np.ptp(poses[a:b+1, 0])), default=-1)
    for d in details:
        a, b = d["start"], d["end"]
        keep = list(range(a, b+1))
        d.update(fit_skipped="", fit_skipped_points=0)
        if params.fit_p and not d["skipped"]:
            anchors = [a] + (np.flatnonzero(protected[a+1:b]) + a+1).tolist() + [b]
            candidate = _rdp_indices(poses, anchors, params.fit_p)
            if len(candidate) < len(keep) and b <= last_base:
                original = _base_schedule(poses[a:b+1], params, b < last_base)
                try:
                    fitted = _base_schedule(poses[candidate], params, b < last_base)
                except ValueError:
                    d["fit_skipped"] = "候选轨迹无法规划"
                else:
                    if original != fitted:
                        d["fit_skipped"] = "底座 000 指令变化"
            if d["fit_skipped"]:
                d["fit_skipped_points"] = len(keep) - len(candidate)
            else:
                keep = candidate
        d.update(keep=keep, after=len(keep))
    return t, poses, strokes, details


def clean(points, params: SmoothParams | None = None):
    """返回时间、整数姿态、运动段。拟合只影响规划时选用的路点。"""
    return prepare_recording(points, params or params_for())[:3]


def _scurve_phases(L: float, V: float, A: float, J: float):
    tj_a = A / J
    if V < A * tj_a:
        tj = math.sqrt(V / J)
        if L >= 2 * V * tj:
            tc = (L - 2 * V * tj) / V
            return [("j", tj, J), ("j", tj, -J), ("c", tc, 0.), ("j", tj, -J), ("j", tj, J)]
        tj2 = (L / (2 * J)) ** (1 / 3)
        return [("j", tj2, J), ("j", tj2, -J), ("j", tj2, -J), ("j", tj2, J)]
    d_full = 0.5 * V * (V / A + tj_a)
    if L >= 2 * d_full:
        ta = V / A - tj_a
        tc = (L - 2 * d_full) / V
        return [("j", tj_a, J), ("a", ta, 0.), ("j", tj_a, -J), ("c", tc, 0.),
                ("j", tj_a, -J), ("a", ta, 0.), ("j", tj_a, J)]
    if L >= 2 * A * tj_a * tj_a:
        ta = (-3 * tj_a + math.sqrt(tj_a * tj_a + 4 * L / A)) / 2
        return [("j", tj_a, J), ("a", ta, 0.), ("j", tj_a, -J),
                ("j", tj_a, -J), ("a", ta, 0.), ("j", tj_a, J)]
    tj2 = (L / (2 * J)) ** (1 / 3)
    return [("j", tj2, J), ("j", tj2, -J), ("j", tj2, -J), ("j", tj2, J)]


def _sample_phases(phases, step: float = STEP_S):
    T = sum(dur for _, dur, _ in phases)
    n = max(4, int(math.ceil(T / step)))
    tt = np.linspace(0.0, T, n + 1)
    starts = []
    x = v = a = 0.0
    for kind, dur, jerk in phases:
        starts.append((x, v, a))
        if kind == "j":
            x = x + v * dur + 0.5 * a * dur * dur + jerk * dur ** 3 / 6
            v = v + a * dur + 0.5 * jerk * dur * dur
            a = a + jerk * dur
        elif kind == "a":
            x = x + v * dur + 0.5 * a * dur * dur
            v = v + a * dur
        else:
            x = x + v * dur
    out = np.empty_like(tt)
    begin = 0.0
    for (kind, dur, jerk), (x0, v0, a0) in zip(phases, starts):
        mask = (tt >= begin - 1e-12) & (tt <= begin + dur + 1e-12)
        tau = np.clip(tt[mask] - begin, 0.0, dur)
        if kind == "j":
            out[mask] = x0 + v0 * tau + 0.5 * a0 * tau * tau + jerk * tau ** 3 / 6
        elif kind == "a":
            out[mask] = x0 + v0 * tau + 0.5 * a0 * tau * tau
        else:
            out[mask] = x0 + v0 * tau
        begin += dur
    out[0], out[-1] = 0.0, x
    return tt, out


def _smooth_path(dense: np.ndarray, step: float, sigma_p: float) -> np.ndarray:
    """在弧长域用高斯核圆滑折线路径，去掉示教折角；两端精确回到示教姿态。

    端点修正用贯穿全段的 smoothstep 权重，避免末端混合回原始折线时重新引入折角。
    """
    if sigma_p <= 0 or len(dense) < 5:
        return dense.copy()
    sigma = max(0.5, sigma_p / step)
    half = max(1, int(math.ceil(3.0 * sigma)))
    if 2 * half >= len(dense):
        half = max(1, (len(dense) - 2) // 2)
        sigma = max(0.5, half / 3.0)
    kernel = np.exp(-0.5 * (np.arange(-half, half + 1) / sigma) ** 2)
    kernel /= kernel.sum()
    out = np.empty_like(dense)
    for j in range(AXES):
        out[:, j] = np.convolve(np.pad(dense[:, j], (half, half), mode="edge"), kernel, mode="valid")
    total = (len(dense) - 1) * step
    w = np.arange(len(dense)) * step / max(total, 1e-9)
    w = w * w * (3.0 - 2.0 * w)
    out += (dense[0] - out[0])[None, :] * (1.0 - w[:, None])
    out += (dense[-1] - out[-1])[None, :] * w[:, None]
    out[0], out[-1] = dense[0], dense[-1]
    return out


def _dense_path(knots: np.ndarray, sigma_p: float = 0.0):
    """折线路径按弧长重采样（步长 ≤0.5 P），再在弧长域高斯圆滑。"""
    seg = np.abs(np.diff(knots, axis=0)).astype(float)
    norms = np.sqrt((seg ** 2).sum(axis=1))
    keep = norms > 1e-9
    if not keep.any():
        raise ValueError("运动段无有效位移")
    knots = np.vstack([knots[:1], knots[1:][keep]])
    norms = norms[keep]
    cs = np.r_[0.0, np.cumsum(norms)]
    L = float(cs[-1])
    count = max(2, int(math.ceil(L / 0.5)))
    dense_s = np.linspace(0.0, L, count + 1)
    dense = np.column_stack([np.interp(dense_s, cs, knots[:, j].astype(float)) for j in range(AXES)])
    if sigma_p > 0:
        dense = _smooth_path(dense, float(dense_s[1] - dense_s[0]), sigma_p)
    return dense_s, dense, L


def _stroke_trajectory(knots: np.ndarray, params: SmoothParams):
    """返回 (tt, Q, info)。弧长域圆滑后的路径按七段 S 曲线推进，再按 12 ms 窗复核 v/a 上限。"""
    dense_s, dense, L = _dense_path(knots, params.path_smooth_p)
    step = float(dense_s[1] - dense_s[0])
    slopes = np.abs(np.diff(dense, axis=0)) / step
    M = slopes.max(axis=0)
    axes = [i for i in range(AXES) if M[i] > 1e-9]
    V = min(float(params.v[i]) / M[i] for i in axes)
    A = min(float(params.a[i]) / M[i] for i in axes)
    J = min(float(params.j[i]) / M[i] for i in axes)
    tt = Q = None
    info = None
    for _ in range(6):
        phases = _scurve_phases(L, V, A, J)
        tt, ss = _sample_phases(phases)
        Q = np.column_stack([np.interp(ss, dense_s, dense[:, j]) for j in range(AXES)])
        dt = float(tt[1] - tt[0])
        h = max(1, int(round(0.012 / dt)))
        if len(Q) <= 4 * h + 2:
            v = np.gradient(Q, dt, axis=0)
            a = np.gradient(v, dt, axis=0)
        else:
            v = (Q[2 * h:] - Q[:-2 * h]) / (2 * h * dt)
            a = (Q[2 * h:] - 2 * Q[h:-h] + Q[:-2 * h]) / (h * dt) ** 2
        rv = float(np.max(np.abs(v) / params.v))
        ra = float(np.max(np.abs(a) / params.a))
        k = max(rv, math.sqrt(ra))
        if k <= 1.05:
            info = dict(seconds=float(tt[-1]), arc_pulses=L, v_limit=float(V),
                        a_limit=float(A), j_limit=float(J), scale=k,
                        max_v=float(np.abs(v).max()), max_a=float(np.abs(a).max()),
                        v_ratio=rv, a_ratio=ra)
            break
        V, A, J = V / k, A / (k * k), J / (k * k * k)
    else:
        raise ValueError("无法在平滑参数内生成轨迹")
    Q[0], Q[-1] = knots[0], knots[-1]
    return tt, Q, info


def _chunk_bounds(tt: np.ndarray, Q: np.ndarray, moving: list[int], params: SmoothParams,
                  dev_max: float = 3.0) -> list[int]:
    """在 2 ms 网格上确定分块边界（毫秒）。

    每块是一条直线指令，切块条件同时限制：
      * 块内轨迹相对弦线的最大偏差 ≤ dev_max P（保持走样准确）；
      * 块起点到候选点的计划速度变化 ≤ dv_max（块长达到 chunk_min_ms 后才强制）；
      * 块长不超过 chunk_max_ms。
    """
    dt = float(tt[1] - tt[0])
    lo = params.chunk_min_ms / 1000.0
    hi = params.chunk_max_ms / 1000.0
    n = len(tt)
    # 仅一次选取运动轴，避免对每条候选弦重复复制整块再切列。
    v = np.gradient(Q, dt, axis=0)[:, moving]
    Q = np.ascontiguousarray(Q[:, moving])
    i0 = 0
    cuts = [0.0]
    while i0 < n - 1:
        v0 = v[i0]
        best = min(i0 + 1, n - 1)
        j = i0 + 1
        while j < n:
            span = float(tt[j] - tt[i0])
            if span > hi + 1e-9:
                break
            if j > i0 + 1:
                if span >= lo - 1e-9 and float(np.abs(v[j] - v0).max()) > params.dv_max + 1e-9:
                    break
                frac = ((tt[i0:j + 1] - tt[i0]) / span)[:, None]
                line = Q[i0][None, :] + (Q[j] - Q[i0])[None, :] * frac
                dev = float(np.abs(Q[i0:j + 1] - line).max())
                if dev > dev_max + 1e-9:
                    break
            best = j
            j += 1
        chosen = best
        if chosen < n - 1 and tt[n - 1] - tt[chosen] < lo - 1e-9:
            chosen = n - 1
        cuts.append(float(tt[chosen]))
        if chosen >= n - 1:
            break
        i0 = chosen
    min_ms = 90          # 过短的块并入下一块，避免同轴指令首尾相接时舍入成重叠
    ms = [0]
    for value in cuts[1:-1]:
        m = int(round(value * 1000))
        if m - ms[-1] >= min_ms:
            ms.append(m)
    end = int(round(float(tt[-1]) * 1000))
    if end - ms[-1] < min_ms and len(ms) > 1:
        ms[-1] = end
    elif end > ms[-1]:
        ms.append(end)
    return ms


def _add(events: dict[int, list], due: int, frames: list[tuple[int, int, int]]) -> None:
    if not frames:
        return
    events.setdefault(int(due), []).extend(frames)


def _plan_stroke(knots, params, audit=None):
    """按段内相对时间生成指令块和采样点，底座保护与正式规划共用。"""
    blocks = []
    sample_points = []
    tt, Q, info = _stroke_trajectory(knots, params)
    moving = [i for i in range(AXES) if float(np.max(np.abs(Q[:, i] - Q[0, i]))) > 0]
    base_moves = 0 in moving
    others = [i for i in moving if i != 0]
    grid = _chunk_bounds(tt, Q, moving, params)
    lead = BASE_LEAD_MS if base_moves else 0
    sent = np.rint(Q[0]).astype(int)
    dt_ms = float(tt[1] - tt[0]) * 1000.0
    if audit is not None:
        audit["low"] = np.minimum(audit["low"], Q.min(axis=0))
        audit["high"] = np.maximum(audit["high"], Q.max(axis=0))

    def target_at(ms: int) -> dict[int, int]:
        idx = min(len(tt) - 1, max(0, int(round(ms / dt_ms))))
        row = np.rint(Q[idx]).astype(int)
        return {axis: int(row[axis]) for axis in moving}

    def emit(start_ms: int, end_ms: int, axes: list[int], due: int, look_ms: int | None = None) -> None:
        target = target_at(end_ms)
        duration = max(60, end_ms - start_ms - params.guard_ms)
        frames = []
        last = end_ms == grid[-1]
        nxt = target_at(look_ms) if look_ms is not None else {}
        for axis in axes:
            value = target[axis]
            delta = value - int(sent[axis])
            if delta == 0:
                continue
            if abs(delta) <= params.deadband[axis] and not last:
                # 死区内的微小变化暂不下发；但若下一块会超过死区，现在就发，避免累积成一次大步。
                if axis in nxt and abs(nxt[axis] - int(sent[axis])) > params.deadband[axis]:
                    pass
                else:
                    continue
            # 死区跳过的位移会积到下一条指令，不能借用已过去的块时长。
            if abs(delta)*1000 > min(params.v[axis], RATE[axis])*duration:
                raise ValueError(f"{axis:03} 名义指令块速率超限")
            if audit is not None:
                # 末块和底座可能合并多个切块，须复核实际块。块内线性叠加端点偏移不改变弦偏差。
                i, j = (min(len(tt)-1, round(ms/dt_ms)) for ms in (start_ms, end_ms))
                line = np.linspace(Q[i, axis], Q[j, axis], j-i+1)
                dev = np.max(np.abs(Q[i:j+1, axis]-line))
                audit["chord"][axis] = max(audit["chord"][axis], dev)
            frames.append((int(axis), int(value), int(duration)))
            sent[axis] = value
        if frames:
            blocks.append((due, frames))

    # 001–005 使用完整网格；000 用同一网格中 ≥300 ms 的子集，避免同轴重叠与事件碰撞。
    for k in range(len(grid) - 1):
        if others:
            look = grid[k + 2] if k + 2 < len(grid) else None
            emit(grid[k], grid[k + 1], others, grid[k] + lead, look)
    if base_moves:
        k = 0
        while k < len(grid) - 1:
            end = k + 1
            while end < len(grid) - 1 and grid[end] - grid[k] < BASE_MIN_MS:
                end += 1
            if grid[-1] - grid[k] < BASE_MIN_MS:
                end = len(grid) - 1
            else:
                while 0 < grid[-1] - grid[end] < BASE_MIN_MS:
                    end += 1
            emit(grid[k], grid[end], [0], grid[k])
            k = end
    for g in grid[1:-1]:
        idx = min(len(tt) - 1, int(round(g / dt_ms)))
        sample_points.append([int(g + lead), [int(round(x)) for x in Q[idx]]])
    t_end = int(round(float(tt[-1]) * 1000.0) + lead)
    sample_points.append([t_end, [int(round(x)) for x in Q[-1]]])
    return blocks, sample_points, info


def _base_schedule(knots, params, protect_end):
    blocks, samples, _ = _plan_stroke(knots.astype(float), params)
    commands = [(due, pulse, duration) for due, frames in blocks
                for axis, pulse, duration in frames if axis == 0]
    return commands, samples[-1][0] if protect_end else None


def _bias_events(start, events, params, audit):
    """先审核整轴，再一次替换全部指令。保持名义采样点、分帧和时序。"""
    table = axis_bias.validate(params.bias_table)
    status, commands, gated = {}, {}, {}
    for axis in range(AXES):
        key = f"{axis:03}"
        curve = table["axes"].get(key)
        lane = [(due, p, ms) for due, frames in events for a, p, ms in frames if a == axis]
        if not lane or axis == 5 or curve is None:
            status[key] = "静止" if not lane else "夹爪保护" if axis == 5 else "无表"
            continue
        low, high = curve["range"]
        if audit["low"][axis] < low or audit["high"][axis] > high:
            status[key] = "轨迹超出覆盖"
            continue
        previous = int(start[axis])
        directions = []
        for _, p, _ in lane:
            directions.append((p > previous) - (p < previous))
            previous = p
        previous = int(start[axis])
        last = int(start[axis])
        candidate, gated_count = [], 0
        for i, (due, p, ms) in enumerate(lane):
            direction = directions[i]
            run_end = i == len(lane) - 1 or directions[i + 1] != direction
            # 同向末块的小步进不反解：避免微调指令小于粘滞死区造成过补偿或停顿。
            gate = bool(direction) and run_end and abs(p - previous) <= params.bias_gate_p
            if direction and not gate:
                q = axis_bias.command(table, axis, p, direction)
                if q is None:
                    break
            elif gate:
                q = p
                if (q - last) * direction < 0:
                    q = last
                gated_count += 1
            else:
                q = p
            candidate.append((due, q, ms, direction, gate))
            previous = p
            last = q
        if len(candidate) != len(lane):
            status[key] = "无覆盖内整数解"
            continue
        if audit["chord"][axis] > 3.0 + 1e-9:
            raise ValueError(f"{key} 前馈实际块弦偏差超过 3 P")
        # 按相邻块中心的时间差核验平均加速度。起停及有空隙时分别与零速比较。
        vmax, amax = min(params.v[axis], RATE[axis]), min(params.a[axis], ACCEL[axis])
        last_q, last_v, last_dt, end = int(start[axis]), 0., 0., 0
        for due, q, ms, direction, gate in candidate:
            dt = ms/1000
            v = (q-last_q)/dt
            if due > end:
                if abs(last_v)*2 > amax*last_dt:
                    raise ValueError(f"{key} 前馈停车加速度超限")
                last_v = last_dt = 0.
            hold_ok = gate and q == last_q
            if ((direction and (v*direction < 0 or (v*direction == 0 and not hold_ok)))
                    or abs(v) > vmax or 2*abs(v-last_v) > amax*(dt+last_dt)
                    or (axis == 0 and ms < BASE_MIN_MS)):
                raise ValueError(f"{key} 前馈指令停段、反向或速度、加速度、时长超限")
            commands[due, axis] = q
            last_q, last_v, last_dt, end = q, v, dt, due+ms
        if abs(last_v)*2 > amax*last_dt:
            raise ValueError(f"{key} 前馈终点加速度超限")
        status[key] = "已覆盖"
        gated[key] = gated_count
    result = [(due, tuple((a, commands.get((due, a), p), ms) for a, p, ms in frames))
              for due, frames in events]
    return result, dict(enabled=True, axes=status, gated=gated)


def plan(points, params: SmoothParams | None = None, *, tier: str | None = None,
         params_path: Path | str | None = None):
    """返回 (points, events, info)。events 为 [(due_ms, [(axis, pulse, duration_ms), ...])]。"""
    params = params or load_params(params_path, tier)
    t, poses, strokes, processing = prepare_recording(points, params)
    if not strokes:
        raise ValueError("没有可复现的运动")
    events: dict[int, list] = {}
    sample_points: list[list] = [[0, [int(x) for x in poses[0]]]]
    counts = [0] * AXES
    chunks = 0
    speed_list: list[dict] = []
    audit = None
    if params.bias_table is not None:
        raw = np.asarray([row[1] for row in points], float)
        audit = dict(low=np.minimum(poses.min(axis=0), raw.min(axis=0)),
                     high=np.maximum(poses.max(axis=0), raw.max(axis=0)), chord=np.zeros(AXES))
    t_prev_end = 0
    prev_knot = 0
    for index, (a, b) in enumerate(strokes):
        hold = min(int(round(float(t[a]))), params.edge_hold_ms) if index == 0 else int(round(float(t[a] - t[prev_knot])))
        t_start = hold if index == 0 else t_prev_end + hold
        knots = (poses[processing[index]["keep"]] if processing else poses[a:b+1]).astype(float)
        blocks, samples, info = _plan_stroke(knots, params, audit)
        speed_list.append(info)
        chunks += len(blocks)
        for due, frames in blocks:
            _add(events, t_start + due, frames)
            for axis, _, _ in frames:
                counts[axis] += 1
        sample_points.extend([t_start + ms, pose] for ms, pose in samples)
        t_prev_end = sample_points[-1][0]
        prev_knot = b
    ordered = [(int(due), tuple(frames)) for due, frames in sorted(events.items())]
    if not ordered:
        raise ValueError("没有可复现的运动")
    check_events([int(x) for x in poses[0]], ordered, params)
    if audit is not None:
        ordered, bias_info = _bias_events(poses[0], ordered, params, audit)
        check_events([int(x) for x in poses[0]], ordered, params)
    duration = max(int(ordered[-1][0] + max(f[2] for f in ordered[-1][1])), int(sample_points[-1][0]))
    sample_points[-1][0] = duration
    info_out = dict(
        profile="stream", tier=params.tier, params=params_dict(params),
        duration_ms=duration,
        events=len(ordered), chunks=chunks, base_chunks=counts[0],
        commands={f"{i:03d}": counts[i] for i in range(AXES)},
        strokes=[(int(a), int(b)) for a, b in strokes],
        speeds=speed_list,
    )
    if processing:
        info_out["processing"] = processing
    if audit is not None:
        info_out["params"].pop("bias_table")
        info_out["bias_compensation"] = bias_info
    return sample_points, ordered, info_out


def check_events(start, events, params: SmoothParams | None = None) -> None:
    """校验下发序列：位置范围、时长、事件顺序、同轴严格不重叠、000 单独成帧、路径净空。"""
    prev_due = -1
    last: dict[int, tuple[int, int]] = {}
    for due, frames in events:
        due = int(due)
        if due < 0 or due < prev_due:
            raise ValueError("事件时间必须非负且不倒退")
        prev_due = due
        if not frames:
            raise ValueError("事件缺少指令")
        axes_in_frame = [int(axis) for axis, _, _ in frames]
        if 0 in axes_in_frame and len(axes_in_frame) > 1:
            raise ValueError("000 必须单独成帧")
        if len(set(axes_in_frame)) != len(axes_in_frame):
            raise ValueError("同一事件重复下发同一轴")
        for axis, pulse, duration in frames:
            if not (0 <= axis < AXES and 500 <= int(pulse) <= 2500 and 1 <= int(duration) <= 9999):
                raise ValueError("指令参数超出有效范围")
            if axis == 0 and duration < BASE_MIN_MS:
                raise ValueError(f"000 底座实际指令时长不得短于 {BASE_MIN_MS} ms")
            if axis in last:
                prev_due_axis, prev_duration = last[axis]
                if due < prev_due_axis + prev_duration:
                    raise ValueError(f"{axis:03d} 新指令早于上一条结束，会打断舵机动作")
            last[axis] = (due, int(duration))
    if not events:
        raise ValueError("没有可执行的指令")
    # 按轴重建分段直线指令路径，抽样检查关节范围与高度门（高度门由配置决定开关）。
    lanes: dict[int, list[tuple[int, int]]] = {}
    for axis in hold_guard.PITCH:
        lane = []
        pos = int(start[axis])
        for due, frames in events:
            for a, pulse, duration in frames:
                if int(a) != axis:
                    continue
                lane.append((due, pos, due + int(duration), int(pulse)))
                pos = int(pulse)
        lanes[axis] = lane
    end_time = max((int(due) + max(int(f[2]) for f in frames) for due, frames in events))
    samples = []
    for at in range(0, end_time + 10, 10):
        pose = [1500] * AXES
        for axis, lane in lanes.items():
            value = int(start[axis])
            for d0, p0, d1, p1 in lane:
                if at >= d1:
                    value = p1
                elif at >= d0:
                    value = int(round(p0 + (p1 - p0) * (at - d0) / max(1, d1 - d0)))
                    break
                else:
                    break
            pose[axis] = value
        samples.append(pose)
    hold_guard.require(samples)


def endpoint_fix(measured, target, cfg, *, round_index=0) -> list[tuple[int, int, int]] | None:
    """按终点回读误差生成闭环补发指令 [(axis, pulse, duration_ms)]。

    只修正 000/001/002/004（003 腕需 E1 标定、005 夹爪不自动加力）。低速慢爬时
    该舵机会在目标前约 20–30 P 停住，所以按实测误差反向超调 fix_overdrive 倍
    （目标 = target + error×系数），时长沿用已验证的 |error|×12 ms（180–600 ms）。
    单轴误差超过 fix_max_p 时不自动补发，返回 None 交回上层报告超限；
    全部在容差内也返回 None。
    """
    frames: list[tuple[int, int, int]] = []
    for axis in FIX_AXES:
        settings = {**cfg, **cfg.get("fix_by_axis", {}).get(f"{axis:03d}", {})}
        tol = settings.get("fix_tol_p", 4.0)
        over = settings.get("fix_overdrive", 1.0)
        max_p = settings.get("fix_max_p", 45.0)
        error = int(target[axis]) - int(measured[axis])
        if abs(error) > max_p:
            return None
        if abs(error) <= tol or round_index >= settings.get("fix_rounds", 2):
            continue
        pulse = int(round(int(target[axis]) + error * over))
        if not 500 <= pulse <= 2500:
            return None
        duration = int(max(180, min(600, abs(error) * 12)))
        frames.append((axis, pulse, duration))
    return frames or None
