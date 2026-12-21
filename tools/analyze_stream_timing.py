"""离线对齐归档运动目标与重建计划。仅分析，不修复。"""
import argparse
from dataclasses import replace
from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import axis_bias
import smooth_motion as sm
from experiments.analysis.common import require
from tools import analyze_stream_trace as trace
from tools.check_recording import read_recording
from tools.offline_report import read_json, save


def align(data, events, name):
    targets = []
    for t, kind, axis, p, ms in trace.samples(data.get("trace", data)):
        if kind in ("endpoint", "fix"):
            break  # 补发共用写前时间戳，不能与运动段混算。
        if kind == "target":
            targets.append((t, axis, p, ms))
    require(targets and len(targets) == sum(len(group) for _, group in events),
            f"{name} 指令数不符，不能对齐")
    rows, previous = [], {}
    for due, frames in events:
        stamp = targets[len(rows)][0]
        for axis, p, ms in frames:
            require(targets[len(rows)] == (stamp, axis, p, ms), f"{name} 第 {len(rows)+1} 条目标或组帧不符")
            last = previous.get(axis)
            row = dict(file=name, axis=axis, due=due, sent=stamp, duration=ms, offset=stamp-due)
            if last:
                planned = due-last["due"]
                observed = stamp-last["sent"]
                row.update(planned_gap=planned, observed_gap=observed, gap_delta=observed-planned,
                           margin=observed-last["duration"])
            rows.append(row)
            previous[axis] = row
    return rows


def stats(rows):
    gaps = [r for r in rows if "margin" in r]
    worst = min(gaps, key=lambda r: r["margin"], default=None)
    return dict(targets=len(rows), early_ms=max(0, -min(r["offset"] for r in rows)),
                late_ms=max(0, max(r["offset"] for r in rows)),
                shortest_gap_delta_ms=min((r["gap_delta"] for r in gaps), default=None),
                longest_gap_delta_ms=max((r["gap_delta"] for r in gaps), default=None),
                below_duration=sum(r["margin"] < 0 for r in gaps),
                below_base_min=sum(r["axis"] == 0 and r["observed_gap"] < sm.BASE_MIN_MS for r in gaps),
                worst=worst)


def analyze(index, points, table, gate):
    plans, rows, excluded = {}, [], []
    for path, meta in trace.inputs([], index):
        require(path.parent == index.resolve().parent, "清单路径越界")
        data = read_json(path)
        run = trace.analyze(data, points[-1][1], name=path.name, meta=meta)
        if not run["completed"] or run["group"] not in trace.GROUPS:
            excluded.append(dict(file=path.name, issues=run["issues"] or ["非对照组"]))
            continue
        tier = run["tier"]
        enabled = run["group"] == "feedforward"
        info = data.get("smooth_info")
        require(isinstance(info, dict) and isinstance(info.get("params"), dict),
                f"{path.name} 缺少计划或参数对象")
        comp = info.get("bias_compensation", {})
        require(isinstance(tier, str) and info.get("profile") == "stream" and info.get("tier") == tier and
                isinstance(comp, dict) and comp.get("enabled", False) is enabled,
                f"{path.name} 计划档位或前馈标记不符")
        if enabled:
            require(info["params"].get("bias_gate_p", 0) == gate, f"{path.name} 门限不符")
        key = tier, enabled
        if key not in plans:
            params = replace(sm.params_for(tier), bias_table=table if enabled else None, bias_gate_p=gate)
            plans[key] = sm.plan(points, params)
        _, events, rebuilt = plans[key]
        expected = rebuilt["params"].copy()
        if enabled:
            expected_comp = rebuilt["bias_compensation"].copy()
            if gate == 0 and "bias_gate_p" not in info["params"]:
                expected.pop("bias_gate_p")  # 门控引入前的全量反解档案
                expected_comp.pop("gated")
            require(comp == expected_comp, f"{path.name} 前馈覆盖或门控摘要不符")
        require(all(info.get(k) == rebuilt[k] for k in ("commands", "events", "duration_ms"))
                and info.get("strokes") == list(map(list, rebuilt["strokes"]))
                and info.get("params") == expected,
                f"{path.name} 计划摘要或参数不符")
        rows.extend(align(data, events, path.name))
    require(rows, "没有可对齐的完整运动轨迹")
    axes = {f"{a:03}": stats([r for r in rows if r["axis"] == a]) for a in sorted({r["axis"] for r in rows})}
    return dict(index=str(index), gate_p=gate, runs=len({r["file"] for r in rows}), excluded=excluded,
                overall=stats(rows), axes=axes, rows=rows)


def render(result):
    lines = ["# 运动发送时序", "", __doc__, "",
             f"清单 {result['index']}，前馈门限 {result['gate_p']} P，纳入 {result['runs']} 次。",
             "相对重建计划统计主机写后整数毫秒戳。每条轴指令计一次，间隔差取同轴实记减计划。",
             "负余量是间隔短于前一指令时长的迹象，不能证明总线或舵机中断。", ""]
    for k, s in [("全局", result["overall"]), *result["axes"].items()]:
        lines.append(f"- {k} 共 {s['targets']} 条，最大提前/滞后 {s['early_ms']}/{s['late_ms']} ms，"
                     f"间隔差范围 {s['shortest_gap_delta_ms']} 至 {s['longest_gap_delta_ms']} ms，"
                     f"短于前一时长 {s['below_duration']} 条，底座低于 300 ms 共 {s['below_base_min']} 条。")
        w = s["worst"]
        if w:
            lines.append(f"  - 最小余量 {w['margin']} ms，{w['file']} 轴 {w['axis']:03}，"
                         f"时刻 {w['sent']} ms，间隔计划/实记 {w['planned_gap']}/{w['observed_gap']} ms。")
    for r in result["excluded"]:
        lines.append(f"- 排除 {r['file']} {'、'.join(r['issues'])}")
    return "\n".join(lines)+"\n"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--index", required=True, type=Path)
    ap.add_argument("--route", required=True, type=Path)
    ap.add_argument("--table", required=True, type=Path)
    ap.add_argument("--gate", required=True, type=float)
    ap.add_argument("--out", type=Path)
    args = ap.parse_args(argv)
    try:
        result = analyze(args.index, read_recording(args.route)["points"], axis_bias.load(args.table), args.gate)
        report = render(result)
        if args.out:
            save(args.out, result, report)
        print(report)
        return int(bool(result["excluded"]))
    except (ValueError, OSError, KeyError, TypeError) as exc:
        ap.error(str(exc))


if __name__ == "__main__":
    raise SystemExit(main())
