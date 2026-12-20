#!/usr/bin/env python3
"""离线对比各复现方式：时长、指令数、同轴重叠、速度/加速度峰值、停顿与换向。

只读取示教记录、只做规划，不打开串口、不下发指令。

用法：
  python tools/bench_motion.py                         # 用 teach_recording.json 对比全部方式
  python tools/bench_motion.py --recording tests/fixtures/...json
  python tools/bench_motion.py --profiles stream:standard,stream:degraded,native
  python tools/bench_motion.py --out docs/reviews/平滑连续运动_benchmark.md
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
from jibot import playback  # noqa: E402

DEFAULT_PROFILES = ("dense:0.5", "dense:1", "group:0.5", "group:1", "native", "board_ip1", "board_ip2",
                    "stream:standard", "stream:degraded", "stream:fragile")
AXIS_NAMES = ["000", "001", "002", "003", "004", "005"]
MICRO_STOP_MS = 80
MICRO_STOP_SPEED = 6.0


def load_recording(path: Path):
    data = json.loads(path.read_text(encoding="utf-8"))
    return data["points"] if isinstance(data, dict) else data


def lane_from_points(points):
    t = np.array([p[0] for p in points], float)
    q = np.array([p[1] for p in points], float)
    return t, q


def lane_from_events(start, events, duration):
    t = np.arange(0, int(duration) + 2, 1.0)
    q = np.tile(np.asarray(start, float), (len(t), 1))
    for axis in range(6):
        cmds = [(due, pulse, dur) for due, frames in events for a, pulse, dur in frames if a == axis]
        if not cmds:
            continue
        pos = float(start[axis])
        cmds.sort()
        for i, ms in enumerate(t):
            value = pos
            for idx, (due, pulse, dur) in enumerate(cmds):
                if ms >= due + dur:
                    value = float(pulse)
                    continue
                if ms >= due:
                    value = value + (pulse - value) * (ms - due) / max(1, dur)
                break
            q[i, axis] = value
        # pos 不需要更新到末尾，逐点重放已覆盖
    return t, q


def motion_stats(t, q):
    """按 1 ms 采样轨道统计每轴峰值速度/加速度、换向次数与微小停顿。"""
    if len(t) < 5:
        return None
    dt = float(np.median(np.diff(t))) / 1000.0
    q = q - q[0]
    v = np.gradient(q, dt, axis=0)
    w = max(1, int(round(0.012 / dt)))
    if len(q) > 2 * w + 1:
        a = (q[2 * w:] - 2 * q[w:-w] + q[:-2 * w]) / (w * dt) ** 2
    else:
        a = np.zeros_like(q)
    stats = {}
    for axis in range(6):
        speed = np.abs(v[:, axis])
        if speed.max() < 5:
            continue
        sign = np.sign(v[:, axis])
        reversed_pairs = 0
        last = 0
        for value in sign:
            if value == 0:
                continue
            if last and value != last:
                reversed_pairs += 1
            last = value
        # 微小停顿：计划仍在运动总区间内，速度低于阈值持续 ≥80 ms。
        moving = np.flatnonzero(speed > MICRO_STOP_SPEED)
        stops = 0
        stop_ms = 0
        if len(moving):
            first, final = moving[0], moving[-1]
            slow = speed[first:final + 1] <= MICRO_STOP_SPEED
            run = 0
            for flag in slow:
                if flag:
                    run += 1
                else:
                    if run * dt * 1000 >= MICRO_STOP_MS:
                        stops += 1
                        stop_ms += int(run * dt * 1000)
                    run = 0
            if run * dt * 1000 >= MICRO_STOP_MS:
                stops += 1
                stop_ms += int(run * dt * 1000)
        stats[axis] = dict(max_v=float(speed.max()),
                           max_a=float(np.abs(a[:, axis]).max()) if len(a) else 0.0,
                           reversals=reversed_pairs, micro_stops=stops, micro_stop_ms=stop_ms)
    return stats


def overlap_stats(events):
    """同轴指令重叠（后一条早于前一条结束 = 打断舵机）、同事件内 000 混发与最小同轴间隔。"""
    lanes: dict[int, list[tuple[int, int, int]]] = {}
    mixed_base = 0
    for due, frames in events:
        axes = [int(a) for a, _, _ in frames]
        if 0 in axes and len(axes) > 1:
            mixed_base += 1
        for a, pulse, dur in frames:
            lanes.setdefault(int(a), []).append((int(due), int(dur)))
    overlaps = 0
    overlap_ms = 0
    min_gap = None
    for lane in lanes.values():
        lane.sort()
        for (d0, t0), (d1, t1) in zip(lane, lane[1:]):
            gap = d1 - (d0 + t0)
            if gap < 0:
                overlaps += 1
                overlap_ms += -gap
            min_gap = gap if min_gap is None else min(min_gap, gap)
    return dict(overlaps=overlaps, overlap_ms=overlap_ms, mixed_base=mixed_base, min_gap=min_gap)


def board_note(profile, points):
    steps = np.diff([p[0] for p in points])
    if len(steps):
        return f"板端 40 ms 节拍 + 8 ms 预瞄，点间隔 {int(steps.min())}–{int(steps.max())} ms（T≈间隔+8 ms）"
    return "板端插补"


def event_boundary_steps(start, events, duration_ms):
    """同轴相邻指令交界处的速度阶跃（P/s）：衡量指令把多少“急动”直接丢给舵机。"""
    lanes: dict[int, list[tuple[int, int, int]]] = {}
    for due, frames in events:
        for axis, pulse, dur in frames:
            lanes.setdefault(int(axis), []).append((int(due), int(pulse), int(dur)))
    peak = 0.0
    for axis, cmds in lanes.items():
        cmds.sort()
        pos = float(start[axis])
        prev_end, prev_v = None, 0.0
        for due, pulse, dur in cmds:
            v = (pulse - pos) / max(1, dur) * 1000.0
            if prev_end is not None:
                if due > prev_end:
                    peak = max(peak, abs(prev_v), abs(v))    # 中间有停留：先减速到 0 再起步
                else:
                    peak = max(peak, abs(v - prev_v))
            prev_end, prev_v = due + dur, v
            pos = float(pulse)
    return peak


def point_boundary_steps(points):
    t, q = lane_from_points(points)
    peak = 0.0
    for axis in range(6):
        seg = np.diff(q[:, axis]) / np.maximum(1.0, np.diff(t)) * 1000.0
        if len(seg) == 0 or np.abs(seg).max() < 5:
            continue
        steps = np.abs(np.diff(seg))
        if len(steps):
            peak = max(peak, float(steps.max()))
    return peak


def bench_one(recording, spec):
    profile, _, arg = spec.partition(":")
    if profile == "stream":
        tier = arg or "standard"
        points, events, info = playback.plan(recording, "stream", tier=tier)
        label = f"stream:{tier}"
    elif profile in ("dense", "group"):
        points, events, info = playback.plan(recording, profile, speed=float(arg or 1.0))
        label = f"{profile}:{arg or 1.0}"
    else:
        points, events, info = playback.plan(recording, profile)
        label = profile
    start = [int(x) for x in recording[0][1]]
    notes = []
    if events:
        t, q = lane_from_events(start, events, info["duration_ms"])
        ov = overlap_stats(events)
        frames = sum(len(f) for _, f in events)
        base_events = sum(1 for _, frames_ in events if [a for a, _, _ in frames_] == [0])
        boundary = event_boundary_steps(start, events, info["duration_ms"])
    else:
        t, q = lane_from_points(points)
        steps = np.diff(t)
        # 电脑分段模式每点一条指令，按“点间隔”近似指令时长；板上模式单独说明。
        if profile.startswith("board"):
            ov = dict(overlaps=None, overlap_ms=None, mixed_base=None, min_gap=None)
            notes.append(board_note(profile, points))
        else:
            ov = dict(overlaps=0, overlap_ms=0, mixed_base=0,
                      min_gap=int(steps.min()) if len(steps) else None)
        frames = 0
        base_events = 0
        boundary = point_boundary_steps(points)
    stats = motion_stats(t, q)
    max_v = max((s["max_v"] for s in stats.values()), default=0.0) if stats else 0.0
    reversals = sum(s["reversals"] for s in stats.values()) if stats else 0
    stops = sum(s["micro_stops"] for s in stats.values()) if stats else 0
    stop_ms = sum(s["micro_stop_ms"] for s in stats.values()) if stats else 0
    return dict(
        label=label, profile=profile, arg=arg, duration_ms=info["duration_ms"],
        points=len(points), events=len(events), frames=frames, base_events=base_events,
        overlaps=ov["overlaps"], overlap_ms=ov["overlap_ms"], mixed_base=ov["mixed_base"],
        min_gap=ov["min_gap"], max_v=max_v, boundary_step=boundary, reversals=reversals,
        micro_stops=stops, micro_stop_ms=stop_ms, notes=notes,
        info=info if profile == "stream" else None,
    )


def render(rows) -> str:
    lines = [
        "| 方式 | 计划时长 s | 采样点 | 发送时刻 | 指令帧 | 同轴重叠 次/ms | 最小同轴间隔 ms | 峰值速度 P/s | 指令边界速度阶跃 P/s | 换向 次 | 低速段 次/ms |",
        "|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    for r in rows:
        overlap = "—" if r["overlaps"] is None else f"{r['overlaps']} / {r['overlap_ms']} ms"
        gap = "—" if r["min_gap"] is None else str(r["min_gap"])
        lines.append(
            f"| {r['label']} | {r['duration_ms'] / 1000:.2f} | {r['points']} | {r['events'] or '—'} | "
            f"{r['frames'] or '—'} | {overlap} | {gap} | {r['max_v']:.0f} | {r['boundary_step']:.0f} | "
            f"{r['reversals']} | {r['micro_stops']} / {r['micro_stop_ms']} ms |")
    lines.append("")
    for r in rows:
        if r["info"]:
            info = r["info"]
            p = info["params"]
            ratios = ", ".join(f"{s['seconds']:.2f}s(v={s['v_ratio']:.2f},a={s['a_ratio']:.2f})"
                               for s in info["speeds"])
            lines.append(f"- **{r['label']}**：{info['chunks']} 块（底座 {info['base_chunks']} 块），"
                         f"示教段 {ratios}；档位参数 v={p['v']}、a={p['a']}、dv_max={p['dv_max']:.0f}、"
                         f"块长 {p['chunk_min_ms']}–{p['chunk_max_ms']} ms、死区 {p['deadband']}。")
        for note in r["notes"]:
            lines.append(f"- **{r['label']}**：{note}")
    return "\n".join(lines) + "\n"


def main() -> int:
    parser = argparse.ArgumentParser(description="离线对比各复现方式")
    parser.add_argument("--recording", default=str(BASE / "teach_recording.json"))
    parser.add_argument("--profiles", default=",".join(DEFAULT_PROFILES))
    parser.add_argument("--out", help="同时把 Markdown 结果写入该文件")
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    try:
        recording = load_recording(Path(args.recording))
    except (OSError, ValueError, KeyError) as error:
        print(f"无法读取录制：{error}", file=sys.stderr)
        return 2
    rows = []
    for spec in args.profiles.split(","):
        spec = spec.strip()
        if not spec:
            continue
        try:
            rows.append(bench_one(recording, spec))
        except (ValueError, TypeError) as error:
            print(f"跳过 {spec}：{error}", file=sys.stderr)
    if not rows:
        print("没有可对比的方案", file=sys.stderr)
        return 2
    text = json.dumps(rows, ensure_ascii=False) if args.json else render(rows)
    print(text)
    if args.out:
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(text, encoding="utf-8")
        print(f"已写入 {out}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
