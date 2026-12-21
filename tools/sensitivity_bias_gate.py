"""扫描前馈末块门控。仅比较离线计划，不能推断真机误差或推荐参数。"""
import argparse
from dataclasses import replace
from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import axis_bias
import smooth_motion as sm
from tools.audit_bias_route import audit
from tools.check_recording import read_recording
from tools.offline_report import save

GATES = (0, 4, 6, 8, 10, 12, 15, 20, 30)


def scan(points, table, gates=GATES):
    axis_bias.validate(table)
    if not gates:
        raise ValueError("至少一个阈值")
    for gate in gates:
        replace(sm.params_for(), bias_gate_p=gate)
    if len(set(gates)) != len(gates):
        raise ValueError("重复阈值")
    rows = []
    for tier in sm.TIERS:
        for gate in gates:
            try:
                plan = audit(points, table, tier, plan=True, gate=gate)["plan"]
            except ValueError as exc:
                plan = dict(ok=False, reason=str(exc))
            if plan["ok"]:
                comp = plan["bias_compensation"]
                plan.update(gated_blocks=sum(comp["gated"].values()),
                            covered=[k for k, v in comp["axes"].items() if v == "已覆盖"])
            rows.append(dict(plan, tier=tier, gate_p=gate))
    return rows


def render(result):
    lines = ["# 门控敏感性", "", __doc__, "", f"路线 {result['route']}，偏置表 {result['table']}。",
             "按轴累计门控块，目标列为最后指令减名义终点（P），静止轴省略。拒绝行无有效计划。", "",
             "|档位|门限 P|事件|时长 ms|门控块|覆盖轴|目标差|审计|", "|---|---:|---:|---:|---:|---|---|---|"]
    for r in result["rows"]:
        prefix = f"|{r['tier']}|{r['gate_p']:g}|"
        if r["ok"]:
            delta = " ".join(f"{a} {v['delta_p']:+}" for a, v in r["final"].items() if v["sent"] is not None)
            lines.append(prefix+f"{r['events']}|{r['duration_ms']}|{r['gated_blocks']}|"
                         f"{','.join(r['covered'])}|{delta}|通过|")
        else:
            lines.append(prefix+"—|—|—|—|—|"+r["reason"]+"|")
    return "\n".join(lines)+"\n"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("route", type=Path)
    ap.add_argument("--table", type=Path, required=True)
    ap.add_argument("--gates", type=float, nargs="+", default=GATES)
    ap.add_argument("--out", type=Path)
    args = ap.parse_args(argv)
    try:
        rows = scan(read_recording(args.route)["points"], axis_bias.load(args.table), args.gates)
        result = dict(route=str(args.route), table=str(args.table), rows=rows)
        report = render(result)
        if args.out:
            save(args.out, result, report)
        print(report)
        return int(any(not row["ok"] for row in rows))
    except (ValueError, OSError) as exc:
        ap.error(str(exc))


if __name__ == "__main__":
    raise SystemExit(main())
