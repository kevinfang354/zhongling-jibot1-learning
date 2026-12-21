"""固定种子合成规划。退出 1 表示异常或独立复查未通过，正常拒绝另计。"""
import argparse
from collections import Counter
from copy import deepcopy
from dataclasses import replace
import hashlib
import json
from pathlib import Path
import random
import sys
from time import perf_counter

import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import axis_bias
import smooth_motion as sm
from tools.offline_report import save


def generate(rng):
    start = [1500, 1960, 2050, 820, 1500, 1350]
    axes = rng.sample(range(6), rng.randint(1, 4))
    points = [[0, start]]
    curves = {}
    for a in axes:
        span = rng.choice([40, 160, 200])
        bounds = [start[a]-span, start[a]+span]
        curves[f"{a:03}"] = dict(range=bounds, targets=bounds, bias_pos=[rng.randint(-6, 6) for _ in bounds],
                                 bias_neg=[rng.randint(-6, 6) for _ in bounds])
    for i in range(rng.choice([1, 1, 2])):
        end = start.copy()
        for a in axes:
            end[a] += rng.choice([-1, 1])*rng.randint(12, 95)
        points.append([250*(i+1), end])
    case = dict(points=points, tier=rng.choice(list(sm.TIERS)), gate=rng.choice([0, 4, 12, 30, 60]),
                table=dict(schema=1, axes=curves), invalid=None)
    mode = rng.randrange(10)
    if mode == 0:
        case.update(gate=-1, invalid="gate")
    elif mode == 1:
        case["invalid"] = "table"
        curves[next(iter(curves))]["bias_neg"] = []
    elif mode == 2:
        case["invalid"] = "recording"
        points[1][0] = rng.choice([0, 901])
    elif mode == 3:
        case["invalid"] = "pulse"
        points[-1][1][axes[0]] = rng.choice([499, 2501])
    return case


def digest(plan):
    return hashlib.sha256(json.dumps(plan, sort_keys=True, allow_nan=False).encode()).hexdigest()


def ensure(ok, message):
    if not ok:
        raise AssertionError(message)


def trajectory(points, params, speeds, chord_hits=None):
    # 加加速度限制针对弧长 S 曲线及其轴向斜率投影，不对离散阶跃做三阶差分。
    _, poses, strokes, _ = sm.prepare_recording(points, params)
    for (a, b), info in zip(strokes, speeds, strict=True):
        knots = poses[a:b+1].astype(float)
        s, dense, length = sm._dense_path(knots, params.path_smooth_p)
        slope = np.abs(np.diff(dense, axis=0)).max(axis=0)/(s[1]-s[0])
        limits = [info[k+"_limit"] for k in "vaj"]
        for limit, bound in zip(limits, (params.v, params.a, params.j)):
            ensure(np.all(slope*limit <= bound+1e-8), "弧长投影超限")
        for _, dt, jerk in sm._scurve_phases(length, *limits):
            ensure(dt >= 0 and np.all(abs(jerk)*slope <= params.j+1e-8), "加加速度超限")
        ensure(info["v_ratio"] <= 1.05 and info["a_ratio"] <= 1.05**2, "采样速度或加速度超限")
        audit = dict(low=poses.min(axis=0), high=poses.max(axis=0), chord=np.zeros(6))
        sm._plan_stroke(knots, params, audit)
        if chord_hits is not None:
            chord_hits.update({f"{i:03}": float(x) for i, x in enumerate(audit["chord"]) if x > 3+1e-9})
        ensure(np.max(audit["chord"]) <= 3+1e-9, "实际块弦偏差超过 3 P")


def inspect(case, details=None):
    points, table = case["points"], case["table"]
    try:
        params = replace(sm.params_for(case["tier"]), bias_gate_p=case["gate"], bias_table=table)
        plan = sm.plan(points, params)
    except ValueError as exc:
        raise Rejected(str(exc)) from exc
    ensure(not case["invalid"], "非法输入被接受")
    path, events, info = plan
    fingerprint = digest(plan)
    ensure(fingerprint == digest(sm.plan(points, params)), "计划哈希不稳定")
    start = path[0][1]
    sm.check_events(start, events, params)
    nominal, reference, _ = sm.plan(points, replace(params, bias_table=None))
    ensure(nominal == path and path[-1][0] == info["duration_ms"], "名义路径或时长变化")
    for key, curve in table["axes"].items():
        lo, hi = curve["range"]
        for sign, field in ((1, "bias_pos"), (-1, "bias_neg")):
            low, high = max(lo, lo+curve[field][0]), min(hi, hi+curve[field][-1])
            for p in (low-1, low, high, high+1):
                q = axis_bias.command(table, int(key), p, sign)
                ensure((q is not None) == (low <= p <= high), "双重覆盖错误")
    previous, sent, ends = start.copy(), start.copy(), [0]*6
    speeds, widths = [0.]*6, [0.]*6
    last_due = -1
    for (due, frames), (at, targets) in zip(events, reference, strict=True):
        ensure(due == at and due > last_due, "时序变化")
        last_due = due
        for (a, q, ms), (axis, p, duration) in zip(frames, targets, strict=True):
            ensure((a, ms) == (axis, duration) and ends[a] <= due, "重叠或轴顺序变化")
            ensure(60 <= ms <= params.chunk_max_ms+sm.BASE_MIN_MS, "时长越界")
            ensure(a or (ms >= 300 and len(frames) == 1), "底座分帧错误")
            status = info["bias_compensation"]["axes"][f"{a:03}"]
            if a == 5 or status != "已覆盖":
                ensure(q == p, "夹爪或未覆盖轴被补偿")
            else:
                dt = ms/1000
                v = (q-sent[a])/dt
                if due > ends[a]:
                    ensure(2*abs(speeds[a]) <= params.a[a]*widths[a], "前馈停车加速度")
                    speeds[a] = widths[a] = 0.
                ensure(2*abs(v-speeds[a]) <= params.a[a]*(dt+widths[a]), "前馈块加速度")
                speeds[a], widths[a] = v, dt
            ensure((q-sent[a])*(p-previous[a]) >= 0, "方向反转")
            ensure(abs(q-sent[a])*1000 <= params.v[a]*ms+1e-8, "实际块速率超限")
            previous[a], sent[a], ends[a] = p, q, due+ms
    ensure(max(ends) <= info["duration_ms"], "指令晚于计划结束")
    ensure(all(2*abs(v) <= a*dt for v, a, dt in zip(speeds, params.a, widths)), "前馈终点加速度")
    hits = {}
    try:
        trajectory(points, params, info["speeds"], hits)
    finally:
        if details is not None:
            for axis, dev in hits.items():
                details[axis] = dict(chord_p=dev, status=info["bias_compensation"]["axes"][axis])
    return fingerprint


class Rejected(Exception):
    """仅首次构造参数或规划拒绝属于正常拒绝。"""


def outcome(case, details=None):
    try:
        return "passed", inspect(case, details)
    except Rejected as exc:
        return "rejected", str(exc)
    except AssertionError as exc:
        return "audit_failed", str(exc)
    except Exception as exc:
        return "exception", f"{type(exc).__name__} {exc}"


def minimize(case, failure):
    # 保持同类别且同原因，逐步删点、去轴和删曲线。
    current = deepcopy(case)
    for i in reversed(range(len(case["points"]))):
        if len(current["points"]) <= 2:
            break
        trial = deepcopy(current)
        trial["points"].pop(i)
        if outcome(trial) == failure:
            current = trial
    for a in range(6):
        trial = deepcopy(current)
        for _, pose in trial["points"][1:]:
            pose[a] = trial["points"][0][1][a]
        if outcome(trial) == failure:
            current = trial
    for k in list(current["table"]["axes"]):
        trial = deepcopy(current)
        del trial["table"]["axes"][k]
        if outcome(trial) == failure:
            current = trial
    return current


def run(seed, count):
    rng = random.Random(seed)
    counts, reasons, examples = Counter(), Counter(), {}
    warnings = []
    for i in range(count):
        case = generate(rng)
        hits = {}
        kind, detail = outcome(case, hits)
        if hits:
            warnings.append(dict(index=i, tier=case["tier"], axes=hits))
        counts[kind] += 1
        if kind != "passed":
            reasons[detail] += 1
        if kind in ("exception", "audit_failed") and detail not in examples:
            examples[detail] = dict(index=i, kind=kind, minimal=minimize(case, (kind, detail)))
    return dict(seed=seed, count=count, counts=dict(counts), reasons=dict(reasons), examples=examples,
                chord_warnings=warnings)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--seed", type=int, default=20261221)
    ap.add_argument("--count", type=int, default=100)
    ap.add_argument("--out", type=Path)
    args = ap.parse_args(argv)
    if args.count < 1:
        ap.error("count 须为正整数")
    start = perf_counter()
    result = run(args.seed, args.count)
    result["elapsed_s"] = perf_counter()-start
    summary = {k: v for k, v in result.items() if k != "chord_warnings"}
    report = json.dumps(summary, ensure_ascii=False, indent=2)
    if args.out:
        try:
            save(args.out, result, "# 合成规划复查\n\n```json\n"+report+"\n```\n")
        except (OSError, ValueError) as exc:
            ap.error(str(exc))
    print(report)
    return int(bool(result["examples"]))


if __name__ == "__main__":
    raise SystemExit(main())
