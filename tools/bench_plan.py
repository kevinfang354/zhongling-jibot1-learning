"""三档离线规划基准。计时不含读盘、摘要计算和独立的内存测量。"""
import argparse
from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path
import platform
from statistics import median
import sys
from time import perf_counter
import tracemalloc

import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import smooth_motion as sm
from tools.audit_bias_route import merge
from tools.check_recording import read_recording
from tools.offline_report import ROOT, save


def synthetic(n):
    if n < 2:
        raise ValueError("合成录制至少 2 点")
    points = []
    for i in range(n):
        p = min(i % 40, 40-i % 40)
        points.append([i*125, [1500, 1950+10*p, 2000+6*p, 1500, 1500, 1500]])
    return points


def digest(plan):
    return sha256(json.dumps(plan, separators=(",", ":"), allow_nan=False).encode()).hexdigest()


def measure(points, params, repeat, memory):
    plan = sm.plan(points, params)
    expected = digest(plan)
    info = plan[2]
    del plan
    times = []
    for _ in range(repeat):
        start = perf_counter()
        plan = sm.plan(points, params)
        times.append((perf_counter()-start)*1000)
        if digest(plan) != expected:
            raise RuntimeError("重复规划结果不同")
        del plan
    peak = None
    if memory:
        if tracemalloc.is_tracing():
            raise ValueError("已有内存跟踪会话，请单独运行")
        tracemalloc.start()
        try:
            sm.plan(points, params)
            peak = tracemalloc.get_traced_memory()[1]
        finally:
            tracemalloc.stop()
    return dict(ok=True, elapsed_ms=times, median_ms=median(times), peak_bytes=peak,
                events=info["events"], chunks=info["chunks"], duration_ms=info["duration_ms"],
                sha256=expected, bias_compensation=info.get("bias_compensation"))


def benchmark(points, repeat, table=None, memory=False):
    if repeat < 1:
        raise ValueError("重复次数须为正数")
    results = []
    for tier in sm.TIERS:
        params = sm.params_for(tier)
        for bias in ([False, True] if table is not None else [False]):
            cfg = replace(params, bias_table=table) if bias else params
            try:
                row = measure(points, cfg, repeat, memory)
            except ValueError as exc:
                row = dict(ok=False, reason=str(exc))
            results.append(dict(tier=tier, bias=bias, **row))
    return dict(points=len(points), repeat=repeat, python=platform.python_version(),
                numpy=np.__version__, machine=platform.machine(), system=platform.system(),
                results=results)


def render(report):
    lines = ["# 离线规划基准", "",
             f"{report['source']}，{report['points']} 点，预热一次后各 {report['repeat']} 次。"
             f"{report['system']} {report['machine']}，Python {report['python']}，NumPy {report['numpy']}。",
             "内存为另一次 tracemalloc 的峰值，未测时留空。", "",
             "|档位|前馈|中位 ms|最小–最大 ms|事件|块|计划 ms|峰值 B|",
             "|---|---|---:|---:|---:|---:|---:|---:|"]
    for row in report["results"]:
        prefix = f"|{row['tier']}|{'开' if row['bias'] else '关'}|"
        if not row["ok"]:
            lines.append(prefix+f"拒绝 {row['reason']}||||||")
            continue
        times = row["elapsed_ms"]
        lines.append(prefix+f"{row['median_ms']:.2f}|{min(times):.2f}–{max(times):.2f}|"
                     f"{row['events']}|{row['chunks']}|{row['duration_ms']}|{row['peak_bytes'] or ''}|")
    return "\n".join(lines)+"\n"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--recording", type=Path)
    source.add_argument("--synthetic", type=int, metavar="N", help="合成 N 点肩肘往返轨迹")
    parser.add_argument("--repeat", type=int, default=5)
    parser.add_argument("--table", type=Path, action="append", help="另测前馈，可重复")
    parser.add_argument("--memory", action="store_true")
    parser.add_argument("--json", action="store_true")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args(argv)
    try:
        path = args.recording or ROOT/"teach_recording.json"
        points = synthetic(args.synthetic) if args.synthetic is not None else read_recording(path)["points"]
        table = merge(args.table) if args.table else None
        report = benchmark(points, args.repeat, table, args.memory)
        report["source"] = "synthetic" if args.synthetic is not None else str(path)
        markdown = render(report)
        if args.out:
            save(args.out, report, markdown)
        print(json.dumps(report, ensure_ascii=False, allow_nan=False) if args.json else markdown)
        return int(any(not row["ok"] for row in report["results"]))
    except (ValueError, RuntimeError, OSError, OverflowError) as exc:
        print(f"基准失败（{exc}）", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
