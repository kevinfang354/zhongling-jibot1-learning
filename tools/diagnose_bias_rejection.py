"""按合并表和肩肘单轴表复算前馈拒绝。候选块仅用于解释，不构成可执行计划。"""
import argparse
from dataclasses import replace
from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import axis_bias
import smooth_motion as sm
from tools.check_recording import read_recording
from tools.offline_report import save
from tools.sensitivity_bias_gate import GATES


def violations(start, events, params, axis):
    """仅对已通过覆盖和弦检查的运动轴，独立重建候选与名义块中心差分。"""
    lane = [(due, p, ms) for due, frames in events for a, p, ms in frames if a == axis]
    prev = last = start[axis]
    old_v = nominal_v = old_dt = 0.
    end = 0
    vmax = float(min(params.v[axis], sm.RATE[axis]))
    amax = float(min(params.a[axis], sm.ACCEL[axis]))
    failures = []
    for i, (due, p, ms) in enumerate(lane):
        dt = ms/1000
        direction = (p > prev)-(p < prev)
        terminal = i+1 == len(lane) or (lane[i+1][1]-p)*direction <= 0
        gated = terminal and abs(p-prev) <= params.bias_gate_p
        if gated:
            q = last if (p-last)*direction < 0 else p
        else:
            q = axis_bias.command(params.bias_table, axis, p, direction)
            if q is None:
                raise ValueError("候选未通过整数解核验")
        if due > end:
            old_v = nominal_v = old_dt = 0.
        v, nv = (q-last)/dt, (p-prev)/dt
        accel = 2*abs(v-old_v)/(dt+old_dt)
        reasons = []
        if v*direction < 0:
            reasons.append("反向")
        if not v and not gated:
            reasons.append("非门控停段")
        if abs(v) > vmax:
            reasons.append("速度")
        if 2*abs(v-old_v) > amax*(dt+old_dt):
            reasons.append("加速度")
        if axis == 0 and ms < sm.BASE_MIN_MS:
            reasons.append("底座时长")
        final = i+1 == len(lane)
        stop = final or lane[i+1][0] > due+ms
        if stop and 2*abs(v) > amax*dt:
            reasons.append("终点加速度" if final else "停车加速度")
        if reasons:
            failures.append(dict(axis=f"{axis:03}", due_ms=due, duration_ms=ms, direction=direction,
                                 gate=gated, terminal=terminal, previous_p=prev, nominal_p=p,
                                 previous_q=last, candidate_q=q, previous_v=old_v, previous_ms=old_dt*1000,
                                 v=v, vmax=vmax, a=accel, amax=amax, stop_a=2*abs(v)/dt if stop else None,
                                 nominal_v=nv, nominal_a=2*abs(nv-nominal_v)/(dt+old_dt), reasons=reasons))
        prev, last, old_v, nominal_v, old_dt, end = p, q, v, nv, dt, due+ms
    return failures


def diagnose(points, table, gates=GATES):
    axes = axis_bias.validate(table)["axes"]
    if not {"001", "002"} <= axes.keys():
        raise ValueError("单轴对照需要 001 和 002 曲线")
    variants = {"合并": table}
    for key in ("001", "002"):
        variants[key] = dict(schema=1, axes={key: axes[key]})
    rows = []
    for tier in sm.TIERS:
        cfg = sm.params_for(tier)
        path, events, _ = sm.plan(points, cfg)
        for gate in gates:
            for name, curves in variants.items():
                params = replace(cfg, bias_table=curves, bias_gate_p=gate)
                row = dict(tier=tier, gate_p=gate, table=name, ok=False, violations=[])
                try:
                    _, _, info = sm.plan(points, params)
                except ValueError as exc:
                    reason = row["reason"] = str(exc)
                    if reason[4:].startswith(("前馈指令", "前馈停车", "前馈终点")):
                        row["violations"] = violations(path[0][1], events, params, int(reason[:3]))
                else:
                    row.update(ok=True, compensation=info["bias_compensation"])
                rows.append(row)
    return rows


def render(rows):
    lines = ["# 前馈拒绝复算", "", __doc__,
             "每行按规划器首个拒绝轴列出该轴全部违规候选，后续块为假设继续。"
             "速度 P/s，加速度绝对值 P/s²。名义列对同一时序另算，不据此放行。", "",
             "|档|表|门限 P|审计|轴 @ ms / 时长|方向 / 门控|名义→候选 P|速度 / 限|加速度 / 限|停车|名义速度 / 加速度|",
             "|---|---|---:|---|---|---|---|---|---|---|---|"]
    for r in rows:
        prefix = f"|{r['tier']}|{r['table']}|{r['gate_p']}|"
        if not r["violations"]:
            lines.append(prefix+("通过" if r["ok"] else r["reason"])+"||||||||")
        for b in r["violations"]:
            stop = "—" if b["stop_a"] is None else f"{b['stop_a']:.3f}"
            lines.append(prefix+f"{','.join(b['reasons'])}|{b['axis']} @ {b['due_ms']} / {b['duration_ms']}|"
                         f"{b['direction']:+} / {b['gate']}|{b['nominal_p']}→{b['candidate_q']}|"
                         f"{b['v']:.3f} / {b['vmax']:g}|{b['a']:.3f} / {b['amax']:g}|{stop}|"
                         f"{b['nominal_v']:.3f} / {b['nominal_a']:.3f}|")
    return "\n".join(lines)+"\n"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("route", type=Path)
    ap.add_argument("--table", type=Path, required=True)
    ap.add_argument("--out", type=Path)
    args = ap.parse_args(argv)
    try:
        points = read_recording(args.route)["points"]
        rows = diagnose(points, axis_bias.load(args.table))
        report = render(rows)
        if args.out:
            save(args.out, dict(route=str(args.route), table=str(args.table), points=len(points), rows=rows), report)
        print(report)
        return int(any(not r["ok"] for r in rows))
    except (ValueError, OSError, OverflowError) as exc:
        ap.error(str(exc))


if __name__ == "__main__":
    raise SystemExit(main())
