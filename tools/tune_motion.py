#!/usr/bin/env python3
"""离线分析复现回读轨迹并推荐平滑参数。只读文件，不打开串口、不下发指令。

轨迹来源：
  * experiments/E0/*/trace.jsonl（t_ms/kind/axis/p/duration_ms）
  * twin_server 的 /api/native-trace 导出（columns + samples）

用法：
  python tools/tune_motion.py                    # 分析 experiments/E0 下全部轨迹
  python tools/tune_motion.py --trace a.jsonl --trace b.json
  python tools/tune_motion.py --write            # 写入 smooth_params.json（平滑连续复现会读取）
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

BASE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(BASE))

import smooth_motion  # noqa: E402
from tools.analyze_endpoint import samples, split_trace

E0_DIR = BASE / "experiments" / "E0"
STALL_MS = 170
STALL_P = 8
STALL_TOL = 1
AXIS_NAMES = ["底座", "肩", "肘", "腕", "横滚", "夹爪"]


def load_trace(path: Path) -> list[tuple[int, str, int, int | None, int | None]]:
    text = path.read_text(encoding="utf-8")
    if path.suffix == ".jsonl":
        rows = [json.loads(line) for line in text.splitlines() if line.strip()]
        sibling = path.with_name("commands.jsonl")
        if sibling.is_file() and not any(r.get("kind") == "target" for r in rows):
            rows += [json.loads(line) for line in sibling.read_text(encoding="utf-8").splitlines()
                     if line.strip()]
        rows.sort(key=lambda r: (int(r["t_ms"]), str(r["kind"])))
        return [(int(r["t_ms"]), str(r["kind"]), int(r["axis"]),
                 None if r.get("p") is None else int(r["p"]),
                 None if r.get("duration_ms") is None else int(r["duration_ms"])) for r in rows]
    motion, _, _ = split_trace(samples(json.loads(text)))
    return motion


def continuous(reads):
    groups = []
    for row in reads:
        if not groups or row[0] - groups[-1][-1][0] > 125:
            groups.append([])
        groups[-1].append(row)
    return groups


def clean_reads(reads):
    result = []
    for group in continuous(reads):
        for i, (ms, p) in enumerate(group):
            if 0 < i < len(group)-1:
                left, right = group[i-1][1], group[i+1][1]
                if abs(left-right) <= STALL_P and min(abs(p-left), abs(p-right)) >= 20:
                    p = (left+right)/2
            result.append((ms, p))
    return result


def stream_fit(start, cmds, move):
    # 所有候选滞后使用同一批连续样本，按实际两端时间计算位移。
    pairs = []
    for group in continuous(move):
        for i, (ms, p) in enumerate(group):
            for t, q in group[i+1:]:
                if t-ms > 300:
                    break
                if t-ms >= 200:
                    pairs.append((ms, t, q-p))
                    break
    if len(pairs) < 6:
        return None
    y = np.array([d for _, _, d in pairs])
    best = None
    for lag in range(0, 401, 10):
        x = np.array([lane_value(start, cmds, t-lag) - lane_value(start, cmds, ms-lag)
                      for ms, t, _ in pairs])
        if x @ x == 0:
            continue
        gain = float(x @ y / (x @ x))
        corr = float(np.corrcoef(x, y)[0, 1]) if np.std(x) and np.std(y) else 0.
        if best is None or corr > best[0]:
            best = corr, lag, gain, float(np.median(np.abs(y-gain*x)))
    if best is None:
        return None
    _, lag, gain, resid = best
    return resid, lag, gain


def split_lanes(trace):
    targets: dict[int, list[tuple[int, int, int]]] = {}
    reads: dict[int, list[tuple[int, int]]] = {}
    for ms, kind, axis, pulse, duration in trace:
        if kind == "target" and pulse is not None and duration:
            targets.setdefault(axis, []).append((ms, pulse, duration))
        elif kind == "read" and pulse is not None:
            reads.setdefault(axis, []).append((ms, pulse))
    for lane in targets.values():
        lane.sort()
    for lane in reads.values():
        lane.sort()
    return targets, reads


def lane_value(start: int, cmds: list[tuple[int, int, int]], ms: float) -> float:
    value = float(start)
    for due, pulse, duration in cmds:
        if ms >= due + duration:
            value = float(pulse)
        elif ms >= due:
            value = value + (pulse - value) * (ms - due) / max(1, duration)
            break
        else:
            break
    return value


def measure_axis(start, cmds, reads, *, stream=False):
    """返回单轴统计：跟踪误差、停顿、滞后、增益、终态误差、静置抖动。"""
    first = cmds[0][0]
    last = max(due + duration for due, _, duration in cmds)
    window = [(ms, p) for ms, p in reads if first <= ms <= last + 800]
    if len(window) < 8:
        return None
    if stream:
        window = [r for group in continuous(window) if len(group) >= 2 for r in group]
        if len(window) < 8:
            return None
    errs = [p - lane_value(start, cmds, ms) for ms, p in window]
    abs_err = np.abs(errs)
    move = [(ms, p) for ms, p in window if first <= ms <= last]
    # 停顿：回读在 ±1 P 内保持 ≥170 ms，而计划位置已经移动 ≥8 P。
    stalls = []
    run = []
    for group in continuous(move):
        run = []
        # 窗口首段静止可能是启动延迟或断读期间刚到位，不能证明中途停下。
        for ms, p in group:
            if stream and run and lane_value(start, cmds, ms) == lane_value(start, cmds, run[-1][0]):
                run = []
            if stream and abs(p - group[0][1]) <= STALL_TOL and not run and (
                    len(group) != len(move) or any(abs(q-group[0][1]) > STALL_TOL for _, q in group)):
                continue
            run.append((ms, p))
            while max(x[1] for x in run) - min(x[1] for x in run) > STALL_TOL:
                run.pop(0)
            begin = run[0][0]
            if len(run) >= 4 and ms - begin >= STALL_MS and abs(lane_value(start, cmds, ms)
                                                                - lane_value(start, cmds, begin)) >= STALL_P:
                if stalls and begin <= stalls[-1][1]:
                    stalls[-1][1] = ms
                else:
                    stalls.append([begin, ms])
    stall_ms = sum(b - a for a, b in stalls)
    stall_n = len(stalls)
    # 滞后与增益：用 ~240 ms 窗口的回读速度与计划速度做时移互相关。
    best = stream_fit(start, cmds, move) if stream else None
    for lag in ([] if stream else range(0, 401, 10)):
        dl, dr = [], []
        for ms, p in move:
            later = [q for t, q in move if 230 <= t - ms <= 260]
            if not later:
                continue
            q = later[len(later) // 2]
            delta_lane = lane_value(start, cmds, ms + 245 - lag) - lane_value(start, cmds, ms - lag)
            delta_read = q - p
            if abs(delta_lane) >= 8:
                dl.append(delta_lane)
                dr.append(delta_read)
        if len(dl) < 6:
            continue
        x = np.asarray(dl)
        y = np.asarray(dr)
        gain = float(x @ y / (x @ x))
        resid = float(np.median(np.abs(y - gain * x)))
        if best is None or resid < best[0]:
            best = (resid, int(lag), gain)
    if best is None:
        lag, gain, resid = 0, 1.0, 0.0
    else:
        resid, lag, gain = best
        gain = float(np.clip(gain, 0.0, 1.5))
    tail = [p for ms, p in window if ms >= last + 300]
    settle = float(np.median(tail) - cmds[-1][1]) if len(tail) >= 3 else 0.0
    # 静置抖动：只在计划位置静止的连续段内看回读的逐点差分噪声。
    runs, run = [], []
    for ms, p in window:
        ref = lane_value(start, cmds, ms)
        still = (abs(lane_value(start, cmds, ms + 60) - ref) < 0.5
                 and abs(ref - lane_value(start, cmds, ms - 60)) < 0.5)
        if still:
            run.append(p)
        else:
            if len(run) >= 5:
                runs.append(run)
            run = []
    if len(run) >= 5:
        runs.append(run)
    jitter = [float(np.std(np.diff(np.asarray(r, float))) / math.sqrt(2)) for r in runs]
    noise = float(np.median(jitter)) if jitter else 0.0
    travel = float(np.abs(np.diff([start] + [p for _, p, _ in cmds])).sum())
    return dict(
        travel=travel, reads=len(window), p50=float(np.percentile(abs_err, 50)),
        p90=float(np.percentile(abs_err, 90)), max_err=float(abs_err.max()),
        bias=float(np.median(errs)), stalls=stalls, stall_n=stall_n, stall_ms=stall_ms,
        lag_ms=int(lag), gain=gain, residual=resid, settle=settle, noise=noise,
        move_ms=(sum(g[-1][0]-g[0][0] for g in continuous(move)) if stream else int(last-first)),
    )


def analyze(trace, *, stream=False):
    targets, reads = split_lanes(trace)
    axes = {}
    for axis, cmds in sorted(targets.items()):
        real = [(due, p, d) for due, p, d in cmds if d > 0]
        if not real:
            continue
        start_reads = reads.get(axis, [])
        if stream:
            start_reads = clean_reads(start_reads)
        start = start_reads[0][1] if start_reads else real[0][1]
        stats = measure_axis(start, real, start_reads, stream=stream)
        if stats and stats["travel"] >= 10:
            stats["frames"] = len(real)
            axes[axis] = stats
    if not axes:
        raise ValueError("轨迹里没有可分析的运动指令")
    return axes


def recommend(axes, tier_hint=None):
    moving = list(axes.values())
    # 底座 000 回读稀疏、腕轴行程很小，不参与增益/滞后统计，避免误判。
    core = [s for axis, s in axes.items() if axis != 0 and s["travel"] >= 100] or moving
    stall_ms = sum(a["stall_ms"] for a in moving)
    move_ms = sum(a["move_ms"] for a in moving)
    stall_ratio = stall_ms / max(1, move_ms)
    gain = min(a["gain"] for a in core)
    lag = max(a["lag_ms"] for a in core)
    p90 = max(a["p90"] for a in core)
    settle = max(abs(a["settle"]) for a in moving)
    noise = max(a["noise"] for a in core)
    if tier_hint:
        tier = tier_hint
    elif stall_ratio <= 0.05 and gain >= 0.85 and lag <= 150:
        tier = "standard"
    elif stall_ratio <= 0.15 and gain >= 0.65 and lag <= 250:
        tier = "degraded"
    else:
        tier = "fragile"
    base = smooth_motion.params_for(tier)
    # 舵机跟不上（增益低）或抖动大（噪声大）时再收一点速度，并放宽死区/分块。
    extra = float(np.clip(gain / 0.80, 0.50, 1.0))
    v = base.v * extra
    a = base.a * extra ** 2
    j = base.j * extra ** 3
    dv = base.dv_max * extra
    dead_margin = float(np.clip(math.ceil(max(settle, 0.0) + p90 * 0.10 + 2.0), 2, 12))
    deadband = np.maximum(base.deadband, dead_margin)
    if noise > 1.5 or stall_ratio > 0.05:
        deadband = np.maximum(deadband, np.minimum(15.0, base.deadband + math.ceil(noise)))
    chunk_min = int(min(400, max(base.chunk_min_ms, round(base.chunk_min_ms / extra))))
    chunk_max = int(min(2500, max(base.chunk_max_ms, round(base.chunk_max_ms / extra))))
    smooth_p = float(min(30.0, base.path_smooth_p * (1.0 + 0.5 * max(0.0, noise - 1.5) + (1 - extra) * 2)))
    notes = [
        f"停顿合计 {stall_ms} ms / 运动 {move_ms} ms（{stall_ratio * 100:.1f}%）",
        f"最差跟踪增益 {gain:.2f}、滞后 {lag} ms、p90 跟踪误差 {p90:.1f} P",
        f"终态残差 {settle:+.1f} P、静置抖动 {noise:.2f} P",
        f"建议 {tier} 档，额外速度系数 {extra:.2f}（增益低于 0.80 时再收速度）",
    ]
    data = dict(smooth_motion.params_dict(base))
    data.update(
        tier=tier,
        v=[round(float(x), 1) for x in v], a=[round(float(x), 1) for x in a],
        j=[round(float(x), 1) for x in j], deadband=[round(float(x), 1) for x in deadband],
        dv_max=round(float(dv), 1), chunk_min_ms=chunk_min, chunk_max_ms=chunk_max,
        path_smooth_p=round(smooth_p, 1), guard_ms=0, late_abort_ms=base.late_abort_ms,
        analysis=dict(stall_ms=stall_ms, move_ms=move_ms, stall_ratio=round(stall_ratio, 3),
                      gain=round(gain, 3), lag_ms=lag, p90=round(p90, 2),
                      settle=round(settle, 2), noise=round(noise, 2), extra=round(extra, 3),
                      axes={f"{axis:03d}": {k: v for k, v in stats.items() if k not in ("stalls",)}
                            for axis, stats in axes.items()}),
        notes=notes,
    )
    return data


def describe(path: Path, axes, data) -> str:
    lines = [f"## {path.name}", "",
             "| 轴 | 行程 P | 指令数 | p90 误差 P | 停顿 次/ms | 滞后 ms | 增益 | 终差 P | 静置抖动 P |",
             "|---|---|---|---|---|---|---|---|---|"]
    for axis, s in axes.items():
        lines.append(f"| {axis:03d} {AXIS_NAMES[axis]} | {s['travel']:.0f} | {s['frames']} | "
                     f"{s['p90']:.1f} | {s['stall_n']}/{s['stall_ms']} | {s['lag_ms']} | "
                     f"{s['gain']:.2f} | {s['settle']:+.1f} | {s['noise']:.2f} |")
    lines += ["", "建议：" + "；".join(data["notes"]),
              f"档位 **{data['tier']}** · v={data['v']} · a={data['a']} · dv_max={data['dv_max']} · "
              f"chunk={data['chunk_min_ms']}–{data['chunk_max_ms']} ms · deadband={data['deadband']} · "
              f"path_smooth_p={data['path_smooth_p']}", ""]
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description="离线分析复现回读轨迹并推荐平滑参数")
    parser.add_argument("--trace", action="append", default=[], help="trace.jsonl 或 native-trace json，可重复")
    parser.add_argument("--e0", action="store_true", help="分析 experiments/E0 下全部 trace.jsonl")
    parser.add_argument("--tier", choices=list(smooth_motion.TIERS), help="强制基线档位")
    parser.add_argument("--write", action="store_true", help="把建议写入参数文件")
    parser.add_argument("--out", default=str(smooth_motion.PARAMS_FILE), help="参数文件路径")
    parser.add_argument("--json", action="store_true", help="只输出建议 JSON")
    args = parser.parse_args()
    paths = [Path(p) for p in args.trace]
    if args.e0 or not paths:
        paths += sorted(E0_DIR.glob("*/trace.jsonl"))
        if not paths:
            print("未找到 experiments/E0/*/trace.jsonl，请用 --trace 指定文件", file=sys.stderr)
            return 2
    all_axes: dict[int, list[dict]] = {}
    reports = []
    for path in paths:
        try:
            axes = analyze(load_trace(path), stream=path.suffix != ".jsonl")
        except (OSError, ValueError, KeyError, TypeError, AttributeError) as error:
            print(f"跳过 {path}：{error}", file=sys.stderr)
            continue
        data = recommend(axes, args.tier)
        all_axes[path.name] = axes
        reports.append((path, axes, data))
    if not reports:
        print("没有可用的轨迹", file=sys.stderr)
        return 2
    # 汇总所有轨迹做最终建议（多条取平均，保守取最差增益/最大滞后）。
    merged: dict[int, dict] = {}
    for _, axes, _ in reports:
        for axis, s in axes.items():
            merged.setdefault(axis, []).append(s)
    combined = {}
    for axis, rows in merged.items():
        combined[axis] = dict(
            travel=max(r["travel"] for r in rows), frames=max(r["frames"] for r in rows),
            p90=max(r["p90"] for r in rows), max_err=max(r["max_err"] for r in rows),
            bias=float(np.mean([r["bias"] for r in rows])),
            stalls=[], stall_n=int(round(np.mean([r["stall_n"] for r in rows]))),
            stall_ms=int(np.mean([r["stall_ms"] for r in rows])),
            move_ms=int(np.mean([r["move_ms"] for r in rows])),
            lag_ms=max(r["lag_ms"] for r in rows), gain=min(r["gain"] for r in rows),
            residual=float(np.mean([r["residual"] for r in rows])),
            settle=float(np.mean([r["settle"] for r in rows])),
            noise=float(np.mean([r["noise"] for r in rows])),
            reads=int(np.mean([r["reads"] for r in rows])), p50=float(np.mean([r["p50"] for r in rows])),
        )
    final = recommend(combined, args.tier)
    if args.json:
        print(json.dumps(final, ensure_ascii=False, indent=2))
    else:
        for path, axes, data in reports:
            print(describe(path, axes, data))
        print("=" * 60)
        print(describe(Path(f"汇总（{len(reports)} 条轨迹）"), combined, final))
    if args.write:
        out = Path(args.out)
        out.write_text(json.dumps(final, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        params = smooth_motion.load_params(out)
        print(f"已写入 {out}（tier={params.tier}, 可被 smooth_motion.load_params 读取）", file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
