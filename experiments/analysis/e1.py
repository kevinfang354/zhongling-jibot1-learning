"""逐轴审核。一停点一 run，同一批可含多轴。"""
from collections import defaultdict
from statistics import median

from .common import BASE, STABLE_P, analyze, describe, flags, pulse, require, same

GRID = range(9, 12)
SWEEPS = (1, 2)
DIRECTIONS = (-1, 1)
WAIT_MS, GAP_MS, DEADLINE_MS, REPEAT_P = 400, 100, 2000, 5


def measure(r):
    flags(r.summary, "hold_ok", "limits_ok", "no_extrapolation")
    cmd, = r.commands
    axis, target = cmd["axis"], cmd["p"]
    direction, sweep = r.tags["direction"], r.tags["sweep"]
    start = pulse(r.tags["start_p"])
    require(cmd["kind"] == "target" and cmd["duration_ms"] > 0 and direction in DIRECTIONS
            and (target-start)*direction > 0 and sweep in SWEEPS, "起点、目标或方向错误")
    reads = [e for e in r.reads if e["axis"] == axis]
    t = [e["t_ms"]-cmd["t_ms"]-cmd["duration_ms"] for e in reads]
    values = [e["p"] for e in reads]
    require(len(t) == 3 and t[0] >= WAIT_MS and t[-1] <= DEADLINE_MS
            and min(b-a for a, b in zip(t, t[1:])) >= GAP_MS
            and max(values)-min(values) <= STABLE_P, "三读时间或稳定性不符")
    return [dict(axis=axis, direction=direction, sweep=sweep, target_p=target, start_p=start,
                 measured_p=median(values), bias_p=median(values)-target,
                 span_p=max(values)-min(values), started=r.meta["started_at"])]


def evaluate(rows):
    reports = []
    for axis in sorted({r["axis"] for r in rows}):
        part = [r for r in rows if r["axis"] == axis]
        same(part, "condition")
        grid = sorted({r["target_p"] for r in part})
        steps = [b-a for a, b in zip(grid, grid[1:])]
        require(len(grid) in GRID and max(steps)-min(steps) <= 1, "点数不足或非等距网格")
        curves = defaultdict(list)
        for sign in DIRECTIONS:
            for sweep in SWEEPS:
                series = sorted((r for r in part if r["direction"] == sign and r["sweep"] == sweep),
                                key=lambda r: r["started"])
                require([r["target_p"] for r in series] == grid[::sign], "缺停点、重复或扫向错误")
                require(all((b["measured_p"]-a["measured_p"])*sign > 0
                            for a, b in zip(series, series[1:])), "非单调")
                for r in series:
                    curves[sign, r["target_p"]].append(r["measured_p"])
        for r in part:
            p = r["target_p"]
            a, b = curves[r["direction"], p]
            r["repeat_p"] = abs(a-b)
            require(abs(a-b) <= REPEAT_P, "复测差超过限值")
            r["backlash_p"] = median(curves[1, p])-median(curves[-1, p])
        bias = "，".join(f"方向 {d:+d} 偏置 P {describe([r['bias_p'] for r in part if r['direction']==d])}"
                         for d in DIRECTIONS)
        reports.append(f"{axis:03d} 轴 {len(part)} 停点，{bias}，"
                       f"正减反 P {describe([r['backlash_p'] for r in part if r['direction']==1 and r['sweep']==1])}")
    return True, "。".join(reports)


def run(base=BASE):
    return analyze("E1", "E1_probe", measure, evaluate, base)


if __name__ == "__main__":
    print(run()[1])
