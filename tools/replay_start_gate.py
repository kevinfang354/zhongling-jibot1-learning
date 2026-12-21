"""R19 negative evidence audit of the two fixed local archives, never a live gate."""
import argparse
from collections import Counter
import json
from pathlib import Path
import re
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tools import analyze_start_conditioning as sc
from tools import model_start_conditioning as model
from tools.offline_report import ROOT, save
from tools.start_gate_protocol import START


def classify(row, pair):
    """Preserve historical outcomes separately from the retrospective vetoes."""
    status = row["status"]
    record = {k:row[k] for k in ("seq", "pair", "pos_in_pair", "order", "letter", "block", "group")}
    record.update(historical=status, eligible=False, preparation_observed="pre" in row,
                  reset_count=row.get("reset_count"), pre_dp=row.get("pre_meta", {}).get("dp"),
                  start_dp=row.get("platform_meta", {}).get("dp"), gap=pair.get("gap"),
                  hold=row.get("hold"), stop=row.get("stop"), original_reason=row.get("reason"))
    reasons = []
    if status == "unattempted":
        decision = "unattempted"
        reasons.append("no_attempt")
    elif status == "failed":
        sc.require(bool(row["platform_meta"]["reason"]) and bool(row["stop"]), "缺预检中止证据")
        decision = "aborted_protection"
        reasons.extend(["platform_stop", "endpoint_absent"])
    elif status == "not_started":
        decision = "not_started"
        reasons.extend([row["gate_reason"], "run_missing", "loop_unknown"])
    else:
        sc.require(status == "completed", "未识别的原始状态")
        decision = "insufficient_documentation"
        if row["warnings"]:
            reasons.append("platform_hold_alert")
        if row["endpoint_median_meta"]["reason"]:
            reasons.append("offline_median_alert")
        if not row["hold"]:
            reasons.append("hold_missing")
        if pair["readable"]:
            reasons.extend(f"pair_gap_{i:03}" for i, gap in enumerate(pair["gap"], 1) if gap > 1)
            if not pair["same_reset"]:
                reasons.append("reset_mismatch")
        else:
            reasons.append("pair_incomplete")
    if "moves" in row:
        chain = model.inspect_moves(row)
        record["loop_1999"] = chain["result"]
        reasons.append("loop_limit" if chain["result"] == "limit" else "loop_unknown")
    if status != "unattempted":
        reasons.extend(["full_window_missing", "independent_missing", "atomic_check_missing"])
    return dict(**record, decision=decision, reasons=reasons)


def replay(data):
    sc.require(tuple(sc.START) == START, "起点冲突")
    rows = data["rows"]
    plan = sc.schedule()
    sc.require(len(rows) == len(plan) and all(
        all(type(row[k]) is type(v) and row[k] == v for k,v in item.items())
        for row,item in zip(rows, plan)), "预定位身份冲突")
    pairs = sc.pair_rows(rows)
    records = [classify(row, pairs[i//2]) for i,row in enumerate(rows)]
    attempted = [r for r in rows if "pre" in r]
    counts = dict(historical=Counter(r["historical"] for r in records),
                  decisions=Counter(r["decision"] for r in records),
                  reasons=Counter(k for r in records for k in r["reasons"]),
                  readable=[p["pair"] for p in pairs if p["readable"]],
                  mismatch=[p["pair"] for p in pairs if p["readable"] and max(p["gap"]) > 1],
                  eligible=[], screens={k:model.screen(attempted,k) for k in ("before","pre","platform")})
    return dict(counts=counts, records=records)


def report(result):
    out = ["# R19 起点门历史证据回放", "",
           "仅核归档，所有位置均无完整原子核验证据，不签发凭据。完成位的缺证判定不改变原完成事实。"
           "告警、三读中位离线筛查及保持缺证分列。首列原因为归档判读顺序，不推断未观测事件的时序。",
           "", "~~~json", json.dumps(result["counts"], ensure_ascii=False, indent=2), "~~~", "",
           "dp 顺序为 001/002/003，gap 为同对 001/002 绝对差，单位 P。— 表示缺失。", "",
           "|位|对/组|历史|回放|pre dp|start dp|gap|原因|", "|---|---|---|---|---|---|---|---|"]
    for r in result["records"]:
        values = [r["seq"], str(r["pair"])+r["letter"], r["historical"], r["decision"],
                  r["pre_dp"], r["start_dp"], r["gap"], "、".join(r["reasons"])]
        out.append("|"+"|".join("—" if v is None else str(v) for v in values)+"|")
    return "\n".join(out)+"\n"


def destination(name):
    sc.require(re.fullmatch(r"gate(?:-[A-Za-z0-9_-]+)?", name), "仅允许 gate 或 gate-后缀")
    dest = ROOT/"logs"/"r19"/name
    sc.require(dest.resolve() == dest and not dest.exists(), "输出必须是 logs/r19 下的新目录")
    return dest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--name", default="gate")
    dest = destination(parser.parse_args().name)
    logs = ROOT/"logs"
    data = sc.analyze(logs/"arm_replication_20261221", logs/"arm_ablation_20261221")
    result = replay(data)
    save(dest, result, report(result))
    print(json.dumps(result["counts"], ensure_ascii=False))


if __name__ == "__main__":
    main()
