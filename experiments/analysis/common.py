"""单批只读分析。所有目录均入账，异常永远不能贡献有效样本。"""
import csv
from dataclasses import dataclass
from datetime import datetime, timedelta
import re
import json
from math import comb
from sys import float_info
from pathlib import Path
from statistics import median

import numpy as np

from jibot.protocol import AXIS_TOLERANCE

BASE = Path(__file__).resolve().parents[1]
BOOTSTRAPS, SEED = 10000, 20261219
STABLE_P = 3


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def number(x):
    require(type(x) in (int, float) and -float_info.max <= x <= float_info.max, "缺少有限数值")
    return x


def pulse(x):
    require(type(x) is int and 500 <= x <= 2500, "无效或缺失回读")
    return x


def flags(data, *keys):
    for k in keys:
        require(data.get(k) is True, f"{k} 未通过或缺失")


def _observations(xs):
    if isinstance(xs, np.ndarray):
        require(xs.ndim == 1, "观测须为一维序列")
        xs = xs.tolist()
    require(isinstance(xs, (list, tuple)), "观测须为数值序列")
    return [number(x.item() if isinstance(x, (np.integer, np.floating)) else x) for x in xs]


def describe(xs):
    xs = _observations(xs)
    if not xs:
        return "无有效观测"
    try:
        with np.errstate(over="raise", invalid="raise"):
            q1, mid, q3 = np.percentile(xs, [25, 50, 75])
            mean = np.mean(xs)
            sd = f"{np.std(xs, ddof=1):.3g}" if len(xs) > 1 else "不可估"
    except FloatingPointError as exc:
        raise ValueError("描述统计溢出") from exc
    return f"均值 {mean:.3g} ± SD {sd}，中位 {mid:g} [Q1 {q1:g}, Q3 {q3:g}]"


def paired_stats(diff):
    diff = _observations(diff)
    require(diff, "配对差须为非空数值序列")
    rng = np.random.default_rng(SEED)
    try:
        with np.errstate(over="raise", invalid="raise"):
            mean = float(np.mean(diff))
            sd = float(np.std(diff, ddof=1)) if len(diff) > 1 else None
            mid = float(np.median(diff))
            samples = rng.choice(diff, size=(BOOTSTRAPS, len(diff)))
            lo, hi = np.percentile(np.median(samples, axis=1), [2.5, 97.5])
    except FloatingPointError as exc:
        raise ValueError("配对统计溢出") from exc
    pos, neg = sum(d > 0 for d in diff), sum(d < 0 for d in diff)
    n = pos + neg
    p = min(1, 2 * sum(comb(n, i) for i in range(min(pos, neg)+1)) / 2**n)
    return dict(mean=mean, sd=sd, median=mid, ci95=[float(lo), float(hi)], p=p, nonzero=n)


def paired_effect(diff):
    return format_effect(diff, paired_stats(diff))


def format_effect(diff, result):
    lo, hi = result["ci95"]
    p, n = result["p"], result["nonzero"]
    return (f"{describe(diff)}，配对中位差 95% bootstrap CI [{lo:g}, {hi:g}]，"
            f"双侧符号检验 p={p:.4g}（非零对 {n}）")


@dataclass
class Run:
    meta: dict
    tags: dict
    summary: dict
    vision: object
    commands: list
    reads: list


def load(folder, exp):
    def one(name):
        return json.loads((folder / name).read_text(encoding="utf8"))

    def events(name):
        return [json.loads(line) for line in (folder / name).read_text(encoding="utf8").splitlines()]

    meta, summary = one("meta.json"), one("summary.json")
    require(meta["run_id"] == folder.name and meta["experiment"] == exp and meta["schema"] == 1,
            "合同或目录不匹配")
    require(summary["status"] == "ok" and summary["estop"] is False, "急停、未完成或状态缺失")
    flags(summary, "safety_ok")
    require(meta["dirty"] is False and all(meta[k] for k in
            ("commit", "settings", "recording_sha256", "started_at", "ipv")), "版本或设置不可核查")
    require(datetime.fromisoformat(meta["started_at"]).utcoffset() == timedelta(0)
            and re.fullmatch("[a-f0-9]{64}", meta["recording_sha256"]), "时间或轨迹摘要无效")
    tags = meta["tags"]
    require(isinstance(tags, dict) and tags["batch"] and tags["condition"], "缺批次或工况")
    require(not tags.get("synthetic") or BASE not in folder.resolve().parents, "禁止混入合成数据")
    commands, reads = events("commands.jsonl"), events("trace.jsonl")
    require(len(commands)+len(reads) == summary["event_count"] and reads, "事件缺失")
    last = -1
    for i, e in enumerate(sorted(commands+reads, key=lambda x: x["seq"])):
        require(e["seq"] == i and number(e["t_ms"]) >= max(0, last), "序号或时钟异常")
        last = e["t_ms"]
    for rows, kinds in [(commands, ("target", "packet")), (reads, ("read",))]:
        require(all(a["seq"] < b["seq"] for a, b in zip(rows, rows[1:])), "文件内事件乱序")
        for e in rows:
            require(e["kind"] in kinds, "事件类型错误")
            if e["kind"] == "packet":
                require(e["frame"], "缺原始帧")
            else:
                require(type(e["axis"]) is int and e["axis"] in range(6), "轴号错误")
                if e["p"] is not None or exp != "E2" or e["kind"] != "read":
                    pulse(e["p"])
    return Run(meta, tags, summary, one("vision.json"), commands, reads)


def endpoint(r):
    flags(r.summary, "settled")
    target = r.summary["nominal_p"]
    require(len(target) == 6 and r.commands, "终点或发令缺失")
    result = {}
    for j in range(6):
        values = [e["p"] for e in r.reads if e["axis"] == j and e.get("endpoint") is True
                  and e["seq"] > r.commands[-1]["seq"]]
        require(len(values) == 3 and max(values)-min(values) <= STABLE_P, f"轴 {j} 三读缺失或未稳")
        err = median(values)-pulse(target[j])
        require(abs(err) <= AXIS_TOLERANCE[j], f"轴 {j} 终差超限")
        result[f"err{j}_p"] = err
        result[f"span{j}_p"] = max(values)-min(values)
    return result


def same(rows, *keys):
    require(rows, "无可核对观测")
    for key in keys:
        require(all(key in row and row[key] == rows[0][key] for row in rows), f"{key} 混批或未匹配")


def pairs(rows, groups, n):
    buckets = {}
    for row in rows:
        group, key = row.get("group"), row.get("pair")
        require(type(key) in (str, int) and str(key).strip(), "配对号无效")
        bucket = buckets.setdefault(key, {})
        require(key and group in groups and group not in bucket, "分组错误或重复配对")
        bucket[group] = row
    require(len(buckets) == n and all(set(b) == set(groups) for b in buckets.values()), "配对不足或超额")
    return list(buckets.values())


def analyze(exp, name, measure, evaluate, base=BASE, draw=None, *, out=None):
    runs = base / "runs"
    folders = sorted(p for p in [*(runs/exp).glob("*"), *runs.glob(exp+"-*")] if p.is_dir())
    rows, failures = [], []
    seen = set()
    for folder in folders:
        row = dict(run_id=folder.name, status="失败", reason="")
        try:
            require(folder.name not in seen, "重复 run_id")
            seen.add(folder.name)
            r = load(folder, exp)
            row.update(batch=r.tags["batch"], condition=r.tags["condition"],
                       track=r.meta["recording_sha256"], commit=r.meta["commit"])
            values = measure(r)
            for value in values:
                rows.append(dict(row, **value, status="有效"))
            require(values, "空观测")
        except (OSError, KeyError, TypeError, ValueError, IndexError, AttributeError, OverflowError) as exc:
            row["reason"] = f"缺文件 {Path(exc.filename).name}" if isinstance(exc, FileNotFoundError) else str(exc)
            try:
                meta = json.loads((folder/"meta.json").read_text(encoding="utf8"))
                row["group"] = meta["tags"].get("group", "")
                row["pair"] = meta["tags"].get("pair", "")
                reason = json.loads((folder/"summary.json").read_text(encoding="utf8")).get("reason")
                if reason:
                    row["reason"] += " / " + str(reason)
            except (OSError, ValueError, KeyError, TypeError, AttributeError):
                pass
            rows.append(row)
            failures.append(row)
    valid = [row for row in rows if row["status"] == "有效"]
    try:
        require(valid, "无有效样本")
        same(valid, "batch", "commit")
        ok, detail = evaluate(valid)
    except (ValueError, TypeError) as exc:
        ok, detail = False, str(exc)
    ok = ok and not failures
    verdict = "达到预注册判据" if ok else "未通过或证据不足"
    report = (f"# {exp} · {verdict}\n\n共 {len(folders)} 次运行，失败或无效 {len(failures)} 次"
              f"（占比 {len(failures)/len(folders):.1%}）。" if folders else f"# {exp} · 无样本\n\n")
    for group in sorted({str(r["group"]) for r in rows if r.get("group")}):
        subset = [r for r in rows if str(r.get("group")) == group]
        report += f"{group} 失败或无效率 {sum(r['status']=='失败' for r in subset)/len(subset):.1%}。"
    report += detail + f"。逐次来源见 [{name}.csv]({name}.csv)。\n"
    dest = base if out is None else out
    table = dest / "tables"
    table.mkdir(parents=True, exist_ok=True)
    fields = list(dict.fromkeys(k for row in rows for k in row)) or ["run_id", "status", "reason"]
    with (table / (name+".csv")).open("w", encoding="utf8", newline="") as f:
        writer = csv.DictWriter(f, fields, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    (table / (name+".md")).write_text(report, encoding="utf8", newline="\n")
    if draw:
        draw(dest, valid)
    return ok, report


def compare(rows, groups, n, primary):
    require(rows and len(groups) >= 2 and n > 0, "缺少配对观测或组别")
    same(rows, "condition", "track", "nominal", "stall_rule")
    blocks = pairs(rows, groups, n)
    before, after = groups[:2]

    def change(key):
        return [abs(number(b[after].get(key)))-abs(number(b[before].get(key))) for b in blocks]

    differences = change(primary)
    checks = [f"err{j}_p" for j in range(6)] + ["stall_ms"]
    worse = [key for key in checks if median(change(key)) > 0]
    for b, delta in zip(blocks, differences):
        b[after]["paired_delta"] = delta
        b[after]["reference_id"] = b[before]["run_id"]
    detail = f"{len(blocks)} 对，{after} 减 {before}，{primary} 的绝对值变化 {paired_effect(differences)}"
    if worse:
        detail += "，恶化指标 " + "、".join(worse)
    if primary == "stall_ms" and any(max(change(f"err{j}_p")) > 0 for j in range(6)):
        return False, detail + "，存在逐对终差恶化"
    medians = [median(abs(b[g][primary]) for b in blocks) for g in (before, after)]
    detail += f"，组中位数 {medians[0]:g} → {medians[1]:g}"
    return median(differences) < 0 and medians[1] < medians[0] and not worse, detail
