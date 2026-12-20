"""离线审计录制与 E1 表的双向覆盖。只给收边建议，不改路线。"""
import argparse
from dataclasses import replace
import json
import math
from pathlib import Path
import sys

import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import axis_bias
import smooth_motion as sm
from tools.check_recording import read_recording
from tools.offline_report import ROOT, save


def merge(paths):
    axes = {}
    for path in paths:
        curves = axis_bias.load(path)["axes"]
        duplicate = axes.keys() & curves.keys()
        if duplicate:
            raise ValueError(f"偏置表重复轴 {sorted(duplicate)}")
        axes.update(curves)
    return axis_bias.validate(dict(schema=1, axes=axes))


def intervals(values):
    result = []
    for p in sorted(values):
        if result and result[-1][1]+1 == p:
            result[-1][1] = p
        else:
            result.append([p, p])
    return result


def coverage(table, axis, bounds):
    curve = table["axes"].get(f"{axis:03}")
    if not curve:
        return dict(status="无表")
    a, b = curve["range"]
    low, high = bounds
    solved = [{p for p in range(a, b+1) if axis_bias.command(table, axis, p, sign) is not None}
              for sign in (1, -1)]
    both = intervals(solved[0] & solved[1])
    # 保留路线范围内最长的连续双向整数区间，等长时取较低的一段。
    candidates = [(max(math.ceil(low), x), min(math.floor(high), y)) for x, y in both]
    best = max(((x, y) for x, y in candidates if x <= y), key=lambda z: z[1]-z[0], default=None)
    margins = [low-a, b-high]
    trim = [best[0]-low, high-best[1]] if best else None
    status = "越界" if min(margins) < 0 else "覆盖" if trim == [0, 0] else "无整数解或区间有缺口"
    return dict(status=status, range=[a, b], margin_p=margins, positive=intervals(solved[0]),
                negative=intervals(solved[1]), both=both, retain=best, trim_p=trim)


def audit(points, table, tier="standard", plan=False, gate=None):
    params = replace(sm.params_for(tier), bias_table=axis_bias.validate(table))
    if gate is not None:
        params = replace(params, bias_gate_p=gate)
    _, poses, strokes, _ = sm.prepare_recording(points, params)
    raw = np.array([row[1] for row in points])
    curves = [sm._stroke_trajectory(poses[a:b+1].astype(float), params)[1] for a, b in strokes]
    axes = {}
    for axis in range(6):
        def extent(values):
            return [float(values[:, axis].min()), float(values[:, axis].max())]

        spans = [extent(raw), extent(poses)]
        samples = [extent(q) for q in curves]
        limits = spans+samples
        total = [min(x for x, y in limits), max(y for x, y in limits)]
        s_curve = [min(x for x, y in samples), max(y for x, y in samples)] if samples else None
        axes[f"{axis:03}"] = dict(raw=spans[0], cleaned=spans[1], s_curve=s_curve, bounds=total,
                                  **coverage(table, axis, total))
    result = dict(tier=tier, points=len(points), axes=axes)
    if plan:
        try:
            path, events, info = sm.plan(points, params)
        except ValueError as exc:
            result["plan"] = dict(ok=False, reason=str(exc))
        else:
            last = {a: p for _, frames in events for a, p, _ in frames}
            final = {f"{a:03}": dict(nominal=p, sent=last.get(a),
                                     delta_p=last[a]-p if a in last else None)
                     for a, p in enumerate(path[-1][1])}
            result["plan"] = dict(ok=True, bias_compensation=info["bias_compensation"],
                                  gate_p=params.bias_gate_p, final=final,
                                  duration_ms=info["duration_ms"], events=info["events"])
    return result


def render(result):
    lines = [f"# {result['tier']} · {result['points']} 点双向覆盖审计（P）", "",
             "余量和收边按低端、高端排列。负余量表示越界。无交集时无法仅靠收边解决。",
             "连续双向覆盖比实际单向目标更保守。005 始终不补偿。建议不代表机械安全许可。", ""]
    for key, v in result["axes"].items():
        lines.append(f"- {key} {v['status']}，原始 {v['raw']}，清理 {v['cleaned']}，S 曲线 {v['s_curve']}")
        if "range" in v:
            lines.append(f"  表 {v['range']}，正向 {v['positive']}，反向 {v['negative']}，"
                         f"余量 {v['margin_p']}，建议收边 {v['trim_p']}，保留 {v['retain']}")
    if "plan" in result:
        plan = result["plan"]
        if not plan["ok"]:
            lines.append(f"\n计划拒绝，{plan['reason']}")
        else:
            info = plan["bias_compensation"]
            lines += ["", f"## 实际计划 · 门控阈值 {plan['gate_p']} P", ""]
            for key, v in plan["final"].items():
                lines.append(f"- {key} {info['axes'][key]}，门控 {info['gated'].get(key, 0)} 块，"
                             f"名义 {v['nominal']}，末指令 {v['sent']}，差 {v['delta_p']}")
    return "\n".join(lines)+"\n"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("recording", type=Path, nargs="?", default=ROOT/"teach_recording.json")
    parser.add_argument("--table", "--bias-table", type=Path, action="append", required=True)
    parser.add_argument("--tier", choices=sm.TIERS, default="standard")
    parser.add_argument("--plan", action="store_true", help="另做离线规划，拒绝时仍保留覆盖报告")
    parser.add_argument("--bias-gate-p", type=float)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args(argv)
    try:
        result = audit(read_recording(args.recording)["points"], merge(args.table),
                       args.tier, args.plan, args.bias_gate_p)
        report = render(result)
        if args.out:
            save(args.out, result, report)
        print(json.dumps(result, ensure_ascii=False, allow_nan=False) if args.json else report)
        return int(args.plan and not result["plan"]["ok"])
    except (OSError, ValueError, OverflowError) as exc:
        print(f"审计失败（{exc}）", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
