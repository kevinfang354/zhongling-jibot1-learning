"""离线复核平台轨迹，以六轴名义终点计算残差。"""
import argparse
import csv
from glob import glob
import json
from pathlib import Path
from statistics import median
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from experiments.analysis import common
from experiments.analysis.common import require
from jibot.protocol import AXIS_TOLERANCE
from tools.analyze_endpoint import samples
from tools.offline_report import read_json, save

GROUPS = ("baseline", "feedforward")
SCOPE = "平台轨迹子集，非完整 E3"
TRACE_CAPACITY = 6000  # twin_server.SharedState.native_trace 是定长队列。


def endpoint(values, axis, nominal):
    # 平台仅对首轮极差大的轴再追加三读，按整组取中位并取整。
    triple = len(values) == 3 and None not in values
    extra = (len(values) == 6 and None not in values
             and max(values[:3])-min(values[:3]) > (25 if axis == 0 else 8))
    valid = triple or extra
    mid = round(median(values)) if valid else None
    span = max(values)-min(values) if valid else None
    err = mid-nominal[axis] if valid else None
    return dict(reads=values, three_reads=triple, extra_reads=extra, median=mid, span=span, residual=err,
                stable=span <= common.STABLE_P if valid else None,
                within=abs(err) <= AXIS_TOLERANCE[axis] if valid else None)


def analyze(data, nominal, *, name="", meta=None):
    require(len(nominal) == 6 and all(map(common.pulse, nominal)), "须指定六轴名义终点")
    require(isinstance(data, dict), "轨迹须为 JSON 对象")
    trace = data.get("trace", data)
    rows = samples(trace)
    sources = (data, trace, meta or {})
    for obj in sources:
        for flag in ("bad", "aborted", "estop", "truncated", "complete"):
            require(flag not in obj or type(obj[flag]) is bool, f"{flag} 须为布尔值")
    tags = {}
    for key in ("group", "pair", "seq", "tier", "condition", "track", "batch"):
        tags[key] = data.get(key)
        if meta and key in meta:
            require(tags[key] in (None, meta[key]), f"{name} 的 {key} 与清单冲突")
            tags[key] = meta[key]
    require(tags["group"] in (None, *GROUPS, "preview"), "未知组别")
    pair = tags["pair"]
    require(pair is None or (type(pair) is int and pair > 0) or
            (isinstance(pair, str) and pair.strip()), "配对号无效")
    ends, overlaps, fixes, checks = {}, [], [], [{}]
    motion = {f"{a:03}": 0 for a in range(6)}
    targets = reads = 0
    issues = []
    for t, kind, axis, p, duration in rows:
        if kind == "endpoint":
            if t < max(ends.values(), default=0):
                issues.append("终点回读早于指令结束")
            checks[-1].setdefault(axis, []).append(p)
            reads += 1
        elif kind in ("target", "fix"):
            if checks[-1]:
                checks.append({})
            if len(checks) > 1 or kind == "fix":
                if len(checks) == 1:
                    checks.append({})
                fixes.append(dict(round=len(checks)-1, axis=axis, ms=t, pulse=p, duration_ms=duration))
            else:
                motion[f"{axis:03}"] += 1
            if t < ends.get(axis, 0):
                overlaps.append(dict(axis=axis, ms=t, early_ms=ends[axis]-t))
            ends[axis] = t+duration
            targets += 1
    if not targets or targets == len(fixes):
        issues.append("缺运动指令")
    if any(obj.get("truncated") or obj.get("dropped") or obj.get("complete") is False
           for obj in sources):
        issues.append("轨迹截断")
    if len(rows) == TRACE_CAPACITY:
        issues.append("达到平台缓存上限，无法排除前部截断")
    info = data.get("smooth_info")
    if isinstance(info, dict) and "commands" in info and info["commands"] != motion:
        issues.append("运动指令数与计划不一致，可能截断")
    stages = []
    for i, check in enumerate(checks):
        stage = {f"{a:03}": endpoint(check.get(a, []), a, nominal) for a in range(6)}
        missing = [k for k, v in stage.items() if v["median"] is None]
        if missing:
            issues.append(f"第 {i+1} 次终点缺有效三读 " + ",".join(missing))
        stages.append(stage)
    aborted = any(obj.get("bad") or obj.get("aborted") or obj.get("estop")
                  or obj.get("status") in ("failed", "aborted", "stopped")
                  for obj in sources)
    if aborted:
        issues.append("记录标记中止或失败")
    axes = {key: dict(value, fixes=[f for f in fixes if f["axis"] == int(key)])
            for key, value in stages[-1].items()}
    three_reads = all(v["three_reads"] for stage in stages for v in stage.values())
    extra = [f"第 {i} 轮 {k}" for i, stage in enumerate(stages, 1) for k, v in stage.items()
             if v["extra_reads"]]
    return dict(file=name, **tags, completed=not issues, issues=sorted(set(issues)),
                status="中止" if aborted else "不完整" if issues else "运动完成",
                targets=targets, endpoint_reads=reads, overlaps=overlaps, timing_ok=not overlaps,
                three_reads=three_reads, extra_checks=extra,
                fix_rounds=len(checks)-1, fixes=fixes, stages=stages, axes=axes,
                within=all(v["within"] for v in axes.values()) if not issues else None)


def summarize(runs):
    buckets, unpaired = {}, []
    for r in runs:
        if not r["completed"] or not r["three_reads"] or r["group"] not in GROUPS or r["pair"] is None:
            unpaired.append(r["file"])
            continue
        block = buckets.setdefault(str(r["pair"]), {})
        require(r["group"] not in block, f"重复配对 {r['pair']} {r['group']}")
        block[r["group"]] = r
    pairs = [k for k, b in buckets.items() if len(b) == 2]
    for b in buckets.values():
        if len(b) < 2:
            unpaired.extend(r["file"] for r in b.values())
    axes = {}
    if pairs:
        ordered = sorted(pairs, key=lambda k: (0, int(k), k) if k.isdecimal() else (1, k))
        matched = [buckets[k][g] for k in ordered for g in GROUPS]
        common.same(matched, "tier", "condition", "track", "batch")
        for key in matched[0]["axes"]:
            x, y = ([buckets[k][g]["axes"][key]["residual"] for k in ordered] for g in GROUPS)
            delta = [abs(b)-abs(a) for a, b in zip(x, y)]
            stats = common.paired_stats(delta)
            axes[key] = dict(median=[median(x), median(y)], absolute=[median(list(map(abs, z))) for z in (x, y)],
                             delta=delta, effect=common.format_effect(delta, stats), stats=stats)
        pairs = ordered
    return dict(scope=SCOPE, order=GROUPS, pairs=pairs, unpaired=unpaired, axes=axes,
                timing_failures=sum(not r["timing_ok"] for r in runs), runs=runs)


def render(result):
    lines = [f"# {SCOPE}", "", f"名义终点 {result['nominal']} P。共 {len(result['runs'])} 次，"
             f"完整配对 {len(result['pairs'])} 对，未配对 {len(result['unpaired'])} 次，"
             f"同轴时间戳重叠 {result['timing_failures']} 次运行。",
             "仅描述完成配对的最终三读，时序告警、极差和超差单列。无疑停与视觉判据，不作正式通过判定。",
             "", "按 baseline、feedforward 排列，差为后者减前者。单位 P。", ""]
    for key, v in result["axes"].items():
        lines.append(f"- {key} 残差中位 {v['median']}，绝对中位 {v['absolute']}，绝对值差 {v['effect']}")
    lines += ["", "## 逐次核对", ""]
    for r in result["runs"]:
        errors = [v["residual"] for v in r["axes"].values()]
        spans = [v["span"] for v in r["axes"].values()]
        extra = "追加三读 " + "、".join(r["extra_checks"]) + "。" if r["extra_checks"] else ""
        lines.append(f"- {r['file']} {r['status']}，目标 {r['targets']} 条，终点 {r['endpoint_reads']} 读，"
                     f"残差 {errors}，极差 {spans}，容差内 {r['within']}，补发 {r['fix_rounds']} 轮，"
                     f"同轴重叠 {len(r['overlaps'])} 条。{extra}{'、'.join(r['issues'])}")
        for fix in r["fixes"]:
            lines.append(f"  - 第 {fix['round']} 轮补发 {fix['axis']:03}，{fix['ms']} ms，"
                         f"{fix['pulse']} P / {fix['duration_ms']} ms")
    return "\n".join(lines)+"\n"


def inputs(patterns, index):
    files = []
    for pattern in patterns:
        matches = sorted(Path(pattern).glob("*.json") if Path(pattern).is_dir() else map(Path, glob(pattern)))
        require(matches, f"未匹配轨迹 {pattern}")
        files.extend(p.resolve() for p in matches)
    manifest = {}
    if index:
        rows = read_json(index)
        if isinstance(rows, dict):
            rows = rows.get("rows")
        require(isinstance(rows, list) and rows, "清单须为非空列表")
        for row in rows:
            require(isinstance(row, dict) and isinstance(row.get("file"), str), "清单须含 file")
            relative = Path(row["file"])
            require(relative.parts and not relative.anchor and ".." not in relative.parts, "清单须为目录内相对路径")
            key = (index.parent/relative).resolve()
            require(index.resolve().parent in key.parents, "清单路径越界")
            require(key not in manifest, "清单文件重复")
            manifest[key] = row
        if not files:
            files = list(manifest)
    require(files and len(files) == len(set(files)), "须提供轨迹且不可重复")
    for path in files:
        require(not manifest or path in manifest, f"清单缺少 {path.name}")
        yield path, manifest.get(path)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--trace", action="append", default=[], help="文件、目录或通配路径，可重复")
    parser.add_argument("--index", "--manifest", type=Path, help="含 file、group、pair 的列表，路径相对清单")
    parser.add_argument("--nominal", required=True, help="六个逗号分隔的名义脉冲")
    parser.add_argument("--out", type=Path, help="logs/ 或临时目录下的新目录")
    args = parser.parse_args(argv)
    try:
        nominal = list(map(int, args.nominal.split(",")))
        runs = [analyze(read_json(p), nominal, name=str(p), meta=meta)
                for p, meta in inputs(args.trace, args.index)]
        result = dict(nominal=nominal, **summarize(runs))
        report = render(result)
        if args.out:
            out = save(args.out, result, report)
            with (out/"runs.csv").open("x", newline="", encoding="utf-8-sig") as f:
                for i, r in enumerate(runs):
                    row = {k: v for k, v in r.items() if k not in ("axes", "stages", "fixes", "overlaps", "issues")}
                    row.update(issues="、".join(r["issues"]), overlaps=len(r["overlaps"]),
                               extra_checks="、".join(r["extra_checks"]))
                    for key, values in r["axes"].items():
                        row[key+"_initial_residual"] = r["stages"][0][key]["residual"]
                        row[key+"_fix_count"] = len(values["fixes"])
                        for field, v in values.items():
                            row[key+"_"+field] = json.dumps(v) if isinstance(v, list) else v
                    if not i:
                        writer = csv.DictWriter(f, list(row))
                        writer.writeheader()
                    writer.writerow(row)
        print(report)
        return 0
    except (OSError, ValueError, csv.Error) as exc:
        print(f"轨迹分析失败（{exc}）", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
