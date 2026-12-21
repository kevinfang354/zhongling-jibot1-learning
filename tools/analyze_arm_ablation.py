"""离线复核三条件消融。只从 trace、起点日志和复位事件重算，再对照采集端汇总。"""
import argparse
import csv
from dataclasses import replace
from datetime import datetime
from itertools import combinations
import json
from pathlib import Path
import re
from statistics import median, mean
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import axis_bias
import smooth_motion as sm
from experiments.analysis.common import describe, paired_stats, pulse, require, STABLE_P
from tools import analyze_stream_timing as timing
from tools import analyze_stream_trace as stream
from tools.check_recording import read_recording
from tools.offline_report import ROOT, read_json, save

GROUPS = ("baseline", "full", "elbow")
AXES = range(6)


def compare(path, actual, reference, differences):
    """Compare keys both ways, including row order within arrays."""
    if isinstance(actual, dict) and isinstance(reference, dict):
        for key in sorted(actual.keys() | reference.keys()):
            if key not in actual or key not in reference:
                differences.append(f"{path}.{key} 缺少{'复算值' if key not in actual else '参考值'}")
            else:
                compare(f"{path}.{key}", actual[key], reference[key], differences)
    elif isinstance(actual, list) and isinstance(reference, list):
        if len(actual) != len(reference):
            differences.append(f"{path} 长度 {len(actual)} ≠ {len(reference)}")
        for i, (x, y) in enumerate(zip(actual, reference)):
            compare(f"{path}[{i}]", x, y, differences)
    elif actual != reference or isinstance(actual, bool) != isinstance(reference, bool):
        differences.append(f"{path} 复算 {actual!r}，参考 {reference!r}")


def log_metrics(log):
    lines = [row["text"] for row in log]
    starts = [i for i, line in enumerate(lines) if line.startswith("起点核对通过")]
    require(starts, "缺起点核对")
    i = starts[-1]  # 平台滚动日志可能还留有前几次运行
    fields = re.findall(r"(\d{3})=([+-]\d+)", lines[i])
    require([k for k, _ in fields] == [f"{a:03}" for a in AXES], "起点残差缺失或重复")
    current = lines[i+1:]
    late = [int(m[1]) for line in current if (m := re.match(r"运动段调度最大延迟 (\d+) ms", line))]
    require(len(late) == 1, "本次调度日志缺失或重复")
    warnings = [line for line in current if line.startswith("复现终点 · ") and "回读平稳" not in line]
    return [int(v) for _, v in fields], late[0], warnings


def audit_run(data, name, start, nominal, check, events=None):
    g, pair, seq = data["group"], data["pair"], data["seq"]
    require(g in GROUPS and data["condition"] == g and data["tier"] == "standard", "未知工况")
    require(all(type(n) is int and n > 0 for n in (seq, pair)), "无效序号")
    require(name == f"run_{seq:02}_{g}_p{pair:02}.json", "文件名与身份不符")
    require(data["bad"] is False and (data.get("aborted_early") is None or data["aborted_early"] is False),
            "失败或中止")
    datetime.fromisoformat(data["time"])
    # 旧工具仅识别两条件。保持其入口不变，已在上面独立核验本批三条件。
    parsed = stream.analyze({k: v for k, v in data.items() if k != "group"}, nominal)
    require(parsed["completed"], "、".join(parsed["issues"]))
    raw = data["trace"]["samples"]
    motion = [r for r in raw if r[1] == "target"][:parsed["targets"]-len(parsed["fixes"])]
    targets = [dict(elapsed_ms=t, axis=a, pulse=p, duration_ms=ms) for t, _, a, p, ms in motion]
    stamps = sorted({r[0] for r in motion})
    counts = {f"{a:03}": sum(row[2] == a for row in motion) for a in AXES}
    require(check["commands"] == counts and check["events"] == len(stamps), "运动指令数或时刻数不符")
    aligned = timing.align(data, events, name) if events is not None else []
    first, final = parsed["stages"][0], parsed["stages"][-1]
    end = [v["residual"] for v in final.values()]
    spans = [v["span"] for v in final.values()]
    initial, late, warnings = log_metrics(data["log"])
    measured = [pulse(p+e) for p, e in zip(start, initial)]
    resets = data["resets"]
    require(isinstance(resets, list) and resets and resets[0]["phase"] == "before", "缺复位记录")
    reasons = []
    pending = False
    for event in resets:
        require(event["phase"] in ("before", "after"), "未知复位阶段")
        require((event["phase"] == "after") == pending, "复位阶段顺序异常")
        pending = False
        if event["phase"] == "before":
            require(type(event["reset"]) is bool, "复位标记异常")
            if event["reset"]:
                pending = True
                reasons.append(event["metrics"]["reason"])
    require(not pending, "复位前后记录不完整")
    stages = parsed["stages"]

    def values(stage, field):
        return {str(a): v[field] for a, v in enumerate(stage.values())}

    reads = {str(a): sum(len(s[f"{a:03}"]["reads"]) for s in stages) for a in AXES}
    summary = dict(endpoint_medians=values(final, "median"), endpoint_spans=values(final, "span"),
                   endpoint_reads_per_axis=reads, endpoint_reads=parsed["endpoint_reads"],
                   residual_first=values(first, "residual"), residual_final=values(final, "residual"),
                   fix_triggered=bool(parsed["fixes"]), fix_targets=parsed["fixes"],
                   sent_axis_commands=len(targets), target_rows=targets)
    label = "示教复现完成" if parsed["within"] else "终点偏差超限"
    endpoint = label+"，实测减目标 P · "+" ".join(f"{a:03}={end[a]:+d}" for a in AXES)
    row = dict(seq=seq, pair=pair, group=g, file=name, bad=False, fix_triggered=summary["fix_triggered"],
               resets=len(reasons), sent_axis_commands=len(targets), endpoint_reads=sum(reads.values()),
               start1_p=initial[1], start2_p=initial[2], late_ms=late, endpoint=endpoint,
               **{"reads"+k: v for k, v in reads.items()})
    return dict(**row, time=data["time"], start=initial, measured_start=measured, end=end, spans=spans,
                change=[e-s for e, s in zip(end, initial)], within=parsed["within"],
                stable=parsed["three_reads"] and all(v["span"] <= STABLE_P for s in stages for v in s.values()),
                reset_reasons=reasons, warnings=warnings, stages=stages, summary=summary,
                csv={k: str(v) for k, v in row.items()}, stamps=stamps,
                timing=timing.stats(aligned) if aligned else None,
                read_misses=[[t, a] for t, k, a, p, _ in raw if k == "read" and p is None],
                tail={str(a): [[t, p] for t, k, j, p, _ in raw if k == "read" and a == j][-10:]
                      for a in (1, 2)})


def group_stats(rows):
    stats = dict(n=len(rows), max_late_ms=max(r["late_ms"] for r in rows),
                 max_span_001_002=max(max(r["spans"][1:3]) for r in rows),
                 fix_count=sum(r["fix_triggered"] for r in rows), reset_count=sum(r["resets"] for r in rows),
                 all_within_tol=all(r["within"] for r in rows))
    for a in (1, 2):
        errors = [r["end"][a] for r in rows]
        stats[f"median_err_{a:03}"] = median(errors)
        stats[f"median_abs_{a:03}"] = median(list(map(abs, errors)))
        stats[f"err_{a:03}_range"] = [min(errors), max(errors)]
        stats[f"median_start_{a:03}"] = median([r["start"][a] for r in rows])
        stats[f"describe_abs_{a:03}"] = describe(list(map(abs, errors)))
        if a == 2:
            stats["mean_err_002"] = mean(errors)
    return stats


def effect(diff):
    return dict(diff_after_minus_before=diff, **paired_stats(diff),
                n_worse=sum(x > 0 for x in diff), n_better=sum(x < 0 for x in diff))


def axis_medians(rows):
    result = dict(n=len(rows))
    for field in ("start", "end", "change"):
        columns = list(zip(*(r[field] for r in rows)))
        result[field] = [median(col) for col in columns]
        result["abs_"+field] = [median(list(map(abs, col))) for col in columns]
    return result


def summarize(runs, failures):
    buckets, groups, diagnostics = {}, {}, {}
    for r in runs:
        block = buckets.setdefault(r["pair"], {})
        require(r["group"] not in block, "重复配对")
        block[r["group"]] = r
    pairs = {}
    for i, block in sorted(buckets.items()):
        pairs[str(i)] = {g: {f"{k}{a}": v for a in (1, 2) for k, v in
                             (("err", r["end"][a]), ("abs", abs(r["end"][a])), ("span", r["spans"][a]))}
                         for g, r in block.items()}
    for g in GROUPS:
        rows = [r for r in runs if r["group"] == g]
        if not rows:
            continue
        groups[g] = group_stats(rows)
        diagnostics[g] = {}
        for label, subset in (("all", rows), ("reset", [r for r in rows if r["resets"]]),
                              ("no_reset", [r for r in rows if not r["resets"]])):
            if subset:
                diagnostics[g][label] = axis_medians(subset)
    complete = [buckets[i] for i in sorted(buckets) if len(buckets[i]) == len(GROUPS)]
    comparisons, sensitivity = {}, {}
    for before, after in combinations(GROUPS, 2):
        if not complete:
            break
        key = f"{after}_vs_{before}"
        comparisons[key], sensitivity[key] = {}, {}
        for a in (1, 2):
            for field in ("end", "change", "start"):
                for kind, transform in (("signed", int), ("abs", abs)):
                    diff = [transform(b[after][field][a])-transform(b[before][field][a]) for b in complete]
                    if field == "end":
                        comparisons[key][f"{kind}_{a:03}"] = effect(diff)
                    else:
                        sensitivity[key][f"{field}_{kind}_{a:03}"] = effect(diff)
            for label, subset in (
                ("same_reset", [b for b in complete if b[before]["resets"] == b[after]["resets"]]),
                ("close_start", [b for b in complete if abs(b[before]["start"][a]-b[after]["start"][a]) <= 1])
            ):
                sensitivity[key][f"{label}_{a:03}"] = [
                    abs(b[after]["end"][a])-abs(b[before]["end"][a]) for b in subset]
    summary = dict(groups=groups, pairs=pairs, comparisons=comparisons, failures=failures,
                   counts={g: v["n"] for g, v in groups.items()},
                   complete=bool(complete) and not failures and len(complete) == len(buckets))
    return summary, diagnostics, sensitivity, len(complete)


def rebuild(folder, plan, route, table):
    points = read_recording(route)["points"]
    require(points[0][1] == plan["start"] and points[-1][1] == plan["nominal"], "路线端点不符")
    full = axis_bias.load(table)
    elbow = {"schema": 1, "axes": {"002": full["axes"]["002"]}}
    events = {}
    for group, bias in zip(GROUPS, (None, full, elbow)):
        params = replace(sm.params_for("standard"), bias_table=bias, bias_gate_p=12 if bias else 0)
        _, events[group], info = sm.plan(points, params)
        live = read_json(folder/f"live_smooth_{group}.json")
        require(live["group"] == group and all(live[k] is True for k in ("events_ok", "duration_ok", "bias_ok"))
                and live["live"]["ok"] is True and live["live_final"] == info["params"], f"{group} 实时校验失败")
        for k in ("events", "duration_ms", "commands", "bias_compensation", "chunks"):
            require(live["live"].get(k) == info.get(k) == plan["checks"][group].get(k), f"{group} {k} 不符")
        require(live["live"]["params"] == info["params"], f"{group} 参数不符")
    return events


def analyze(folder, route=None, table=None):
    plan = read_json(folder/"plan_check.json")
    for field in ("start", "nominal"):
        require(len(plan[field]) == 6 and all(map(pulse, plan[field])), "需要六轴名义值")
    require(bool(route) == bool(table), "路线和偏置表须同时提供")
    events = rebuild(folder, plan, route, table) if route else {}
    manifest = read_json(folder/"run_plan.json")
    expected, seen = {}, set()
    for row in manifest:
        seq, pair, g = row["seq"], row["pair"], row["group"]
        require(type(seq) is int and seq > 0 and type(pair) is int and pair > 0 and g in GROUPS
                and seq not in expected and (pair, g) not in seen, "清单重复或无效")
        seen.add((pair, g))
        expected[seq] = f"run_{seq:02}_{g}_p{pair:02}.json"
    require(expected and len({p for p, _ in seen})*3 == len(seen), "计划缺组")
    files = {p.name for p in folder.glob("run_*.json") if p.name != "run_plan.json"}
    failures = sorted(f"计划外文件 {f}" for f in files-set(expected.values()))
    runs, differences, missing = [], [], []
    for row in sorted(manifest, key=lambda r: r["seq"]):
        name = expected[row["seq"]]
        try:
            data = read_json(folder/name)
            require(all(row[k] == data[k] for k in ("seq", "pair", "group", "condition", "tier")), "计划冲突")
            check = plan["checks"][row["group"]]
            require(check["ok"] is True, "计划未通过")
            run = audit_run(data, name, plan["start"], plan["nominal"], check, events.get(row["group"]))
        except (OSError, ValueError, TypeError, KeyError, IndexError, AttributeError) as exc:
            failures.append(f"{name} {exc}")
            continue
        runs.append(run)
        if "summary" in data:
            compare(name+".summary", run["summary"], data["summary"], differences)
        else:
            missing.append(name+".summary")
        compare(name+".endpoint", run["endpoint"], data.get("endpoint"), differences)
    summary, diagnostics, sensitivity, n = summarize(runs, failures)
    if (folder/"summary.json").is_file():
        compare("summary.json", summary, read_json(folder/"summary.json"), differences)
    else:
        missing.append("summary.json")
    if (folder/"per_run.csv").is_file():
        with (folder/"per_run.csv").open(encoding="utf-8-sig", newline="") as file:
            reference = list(csv.DictReader(file))
        require(len({row["file"] for row in reference}) == len(reference), "CSV 文件名重复")
        compare("per_run.csv", {r["file"]: r["csv"] for r in runs},
                {r["file"]: r for r in reference}, differences)
    else:
        missing.append("per_run.csv")
    order = [r["seq"] for r in sorted(runs, key=lambda r: datetime.fromisoformat(r["time"]))]
    return dict(summary=summary, diagnostics=diagnostics, sensitivity=sensitivity, complete_pairs=n,
                start=plan["start"], nominal=plan["nominal"], planned=sorted(expected), actual=order,
                aligned=bool(events), differences=differences, missing_references=missing, runs=runs)


def render(result):
    s = result["summary"]
    lines = ["# 三条件轨迹复核（探索性）", "",
             f"完成 {len(result['runs'])}/{len(result['planned'])}，完整三元组 {result['complete_pairs']}，"
             f"计划对齐 {result['aligned']}，参考差异 {len(result['differences'])}。",
             f"按记录时间排序的计划序号 {result['actual']}。"]
    if result["actual"] != result["planned"]:
        lines.append("实际顺序与计划不符。配对按编号，仅作描述。")
    for g, v in s["groups"].items():
        lines.append(f"- {g} 六轴终差中位 {result['diagnostics'][g]['all']['end']} P，"
                     f"复位 {v['reset_count']} 次，调度最大延迟 {v['max_late_ms']} ms。")
    for key, stats in s["comparisons"].items():
        for metric, v in stats.items():
            lines.append(f"- {key} {metric} 中位差 {v['median']} P，95% CI {v['ci95']}，p={v['p']}。")
    lines += ["", "## 逐次核对", ""]
    for r in result["runs"]:
        lines.append(f"- {r['file']} 起点 {r['start']}，终差 {r['end']}，极差 {r['spans']} P，"
                     f"容差内 {r['within']}，三读稳定 {r['stable']}，补发 {r['fix_triggered']}，"
                     f"复位 {r['resets']}，空回读 {r['read_misses']}，发送时刻 {r['stamps']} ms。")
    for title, items in (("失败或缺失", s["failures"]), ("未提供参考", result["missing_references"]),
                         ("逐项差异", result["differences"])):
        lines += ["", "## "+title, ""] + (["- "+item for item in items] or ["无"])
    return "\n".join(lines)+"\n"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--route", type=Path)
    parser.add_argument("--table", type=Path)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args(argv)
    try:
        for path in vars(args).values():
            require(not path or not path.drive.startswith("\\\\"), "不接受网络路径")
        if args.out:
            require(ROOT/"logs" in args.out.resolve().parents, "仅允许在 logs 下新建目录")
        result = analyze(args.folder, args.route, args.table)
        report = render(result)
        if args.out:
            save(args.out, result, report)
        print(report)
        return int(not result["summary"]["complete"] or bool(result["differences"] or result["missing_references"])
                   or any(not r["within"] or not r["stable"] for r in result["runs"]))
    except (OSError, ValueError, KeyError, TypeError, AttributeError, csv.Error) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    raise SystemExit(main())
