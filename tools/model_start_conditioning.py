"""R18 offline diagnostics. Fixed historical commands only, no device or runner imports."""
import argparse
from collections import Counter
from pathlib import Path
from statistics import mean, median
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tools.analyze_start_conditioning import analyze, export_csv, require, save


def policy(target, measured, attempts):
    """Archived ordinary manual 001/002 branch. Does not evaluate safety or send."""
    error = target-measured
    if abs(error) <= 4:
        return "band", None
    if attempts >= 2:
        return "limit", None
    return "correct", max(500, min(2500, target+max(-80, min(80, error))))


def inspect_moves(row):
    moves = row["moves"]
    # Only the last elbow target has an anchor in every surviving run.
    chain = [m for m in moves if m["target"] == 1999 and m["axis"] == "002"]
    require(chain and chain[0]["kind"] == "→ P", "缺末次肘轴定位锚点")
    actual, sent, result = [], [], "silent"
    for m in chain[1:]:
        require(result == "silent", "结束后仍有校正")
        actual.append(m["actual"])
        action, value = policy(1999, m["actual"], len(sent))
        require(action == {"闭环校正":"correct","闭环到位":"band","闭环结束":"limit"}[m["kind"]]
                and value == m["corrected"], "校正与普通点动逻辑不符")
        if action == "correct":
            sent.append(value)
        else:
            result = action
    branch = ("silent" if not actual else "cross" if min(actual)<1999<max(actual)
              else "above" if min(actual)>1999 else "other")
    return dict(seq=row["seq"], branch=branch, readings=actual, corrections=sent, result=result,
                final_error=1999-actual[-1] if result != "silent" else None,
                before=row["before_meta"]["dp"][1], after=row["after_meta"]["dp"][1],
                pre=row["pre_meta"]["dp"][1], platform=row["platform_meta"]["dp"][1],
                status=row["status"])


def toy(offset, play, lag, initial):
    # Illustrative backlash/play operator and incomplete settling, in P.
    # Unknown position at the final approach is varied, not imputed per run.
    x, cmd, readings, corrections = initial, 1999, [], []
    while True:
        equilibrium = min(cmd+offset+play, max(cmd+offset-play, x))
        x += (equilibrium-x)*(1-lag)
        y = round(x)
        readings.append(y)
        action, cmd = policy(1999,y,len(corrections))
        if action != "correct":
            return dict(offset=offset, play=play, lag=lag, initial=initial, readings=readings,
                        corrections=corrections, stop=action, residual=y-2007)
        corrections.append(cmd)


def predict(rows):
    """Leave one scheduled block out. Median and five nearest before poses."""
    predictions = []
    for r in rows:
        train = [t for t in rows if t["block"] != r["block"]]
        def distance(t):
            return sum(abs(a-b) for a,b in zip(r["before_meta"]["dp"], t["before_meta"]["dp"]))
        ranked = sorted(train, key=distance)
        for name, sample in (("median",train), ("near",ranked[:5])):
            y = r["pre_meta"]["dp"][:2]
            pred = [median(t["pre_meta"]["dp"][j] for t in sample) for j in range(2)]
            predictions.append(dict(seq=r["seq"], block=r["block"], model=name, actual=y, pred=pred,
                                    train_seq=[t["seq"] for t in sample],
                                    error=[abs(a-b) for a,b in zip(y,pred)]))
    return predictions


def score(rows):
    return dict(n=len(rows), mae=[round(mean(r["error"][j] for r in rows),3) for j in range(2)],
                within_one=sum(max(r["error"]) <= 1 for r in rows))


def continuity(a,b):
    return max(abs(x-y) for x,y in zip(a[1:3],b[1:3])) <= 1


def screen(rows, phase):
    """Count historical opportunities only. No safety clearance or rematching."""
    def observed(r):
        meta = r.get(phase+"_meta")
        if not meta or meta["reason"] or max(map(abs,meta["dp"][:2])) > 5:
            return False
        if phase == "before":
            return abs(meta["dp"][2]) <= 10  # single snapshot, stability unknown
        return not r["gate_reason"] and (phase == "pre" or r["status"] == "completed")

    both, matched = [], []
    for a,b in zip(rows[::2],rows[1::2]):
        require(a["pair"] == b["pair"] and a["pos_in_pair"] == 1 and b["pos_in_pair"] == 2,
                "不允许跨对拼接")
        if observed(a) and observed(b):
            both.append(a["pair"])
            u,v = [r[phase+"_meta"]["dp"][:2] for r in (a,b)]
            if max(abs(x-y) for x,y in zip(u,v)) <= 1 and a["reset_count"] == b["reset_count"]:
                matched.append(a["pair"])
    return dict(singles=sum(map(observed, rows)), both=both, matched=matched)


def model(data):
    rows = [r for r in data["rows"] if "pre" in r]
    done = [r for r in rows if r["status"] == "completed"]
    chains = [inspect_moves(r) for r in rows if "moves" in r]
    prior = data["prior"]
    adjacent = [(a,b) for a,b in zip(prior,prior[1:]) if a["group"] == b["group"] and not b["resets"]]
    prior_stats = {}
    for group in ("baseline","full","elbow"):
        batch = [r for r in prior if r["group"] == group]
        prior_stats[group] = dict(n=len(batch), resets=sum(r["resets"] for r in batch),
                                  in_window=sum(max(map(abs,r["start"][1:3])) <= 5 for r in batch),
                                  tail=[r["seq"] for r in batch if r["end"][2]>=8])
    predictions = predict(rows)
    validation = {name:score([p for p in predictions if p["model"] == name]) for name in ("median","near")}
    validation["folds"] = {f"{name}_{b}":score([p for p in predictions if p["model"] == name and p["block"]==b])
                           for name in ("median","near") for b in range(1,7)}
    scenarios = [toy(o,h,l,y) for o in (-6,0,6,10) for h in (0,4,8)
                 for l in (0,.25,.5) for y in (1982,1995,2007)]
    branches = {}
    for name in sorted({r["branch"] for r in chains}):
        sample = [r for r in chains if r["branch"] == name]
        branches[name] = dict(n=len(sample), limits=sum(r["result"]=="limit" for r in sample),
                              pre=Counter(r["pre"] for r in sample),
                              seq=[r["seq"] for r in sample])
    gates = Counter("both" if abs(a)>5 and abs(b)>5 else "001" if abs(a)>5 else "002" if abs(b)>5 else "inside"
                    for a,b in (r["pre_meta"]["dp"][:2] for r in rows))
    counts = dict(windows=gates, unstable=[r["seq"] for r in rows if not r["stable"]],
                  screens={k:screen(rows,k) for k in ("before","pre","platform")},
                  median_alerts=[r["seq"] for r in done if r["endpoint_median_meta"]["reason"]],
                  hold_missing=[r["seq"] for r in done if not r["hold"]],
                  pre_guard=[r["seq"] for r in rows if r["pre_meta"]["reason"]],
                  hold_saved=sum(bool(r["hold"]) for r in done),
                  pre_distribution=[Counter(r["pre_meta"]["dp"][i] for r in rows) for i in range(2)],
                  moves=Counter(f"{m['target']}/{m['kind']}" for r in rows for m in r.get("moves",[])),
                  branches=branches, validation=validation, prior=prior_stats,
                  prior_continuity=[sum(continuity(a["end"],b["start"]) for a,b in adjacent),len(adjacent)],
                  scenario_stop=Counter(r["stop"] for r in scenarios),
                  scenario_in_window=sum(abs(r["residual"])<=5 for r in scenarios))
    return dict(counts=counts, chains=chains, predictions=predictions, scenarios=scenarios)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("replication", type=Path)
    parser.add_argument("ablation", type=Path)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    result = model(analyze(args.replication,args.ablation))
    c = result["counts"]
    report = ["# 起点条件诊断", "", "PREP 窗口计数（含不稳） "+str(dict(c["windows"])),
              "", "## 002 末次定位日志", "", "|分支|可见数|次数用尽|pre 残差频数 P|",
              "|---|---:|---:|---|"]
    for k,v in c["branches"].items():
        report.append(f"|{k}|{v['n']}|{v['limits']}|{dict(v['pre'])}|")
    report += ["", "silent 只表示未见后续行。缺未启动位闭环日志。", "", "## 按计划块留出", ""]
    for name in ("median","near"):
        v = c["validation"][name]
        report.append(f"- {name} 两轴 MAE {v['mae']} P，同时误差 ≤1 P 为 {v['within_one']}/{v['n']}。")
    report += ["", "## 假设敏感性", "", f"108 个等权网格的停止状态 {dict(c['scenario_stop'])}。"
               "不含路径、载荷和安全检查，末次读数不等于静置后状态。网格频数不能估计通过率或推荐参数。"]
    dest = save(args.out,result,"\n".join(report)+"\n")
    for name in ("chains","predictions","scenarios"):
        export_csv(dest/(name+".csv"),result[name])
    print("\n".join(report))


if __name__ == "__main__":
    main()
