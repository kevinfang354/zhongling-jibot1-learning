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


def endpoint(values, axis, nominal):
    valid = len(values) == 3 and None not in values
    mid = median(values) if valid else None
    span = max(values)-min(values) if valid else None
    err = mid-nominal[axis] if valid else None
    return dict(reads=values, median=mid, span=span, residual=err,
                stable=span <= common.STABLE_P if valid else None,
                within=abs(err) <= AXIS_TOLERANCE[axis] if valid else None)


def analyze(data, nominal, *, name="", meta=None):
    require(len(nominal) == 6 and all(map(common.pulse, nominal)), "须指定六轴名义终点")
    require(isinstance(data, dict), "轨迹须为 JSON 对象")
    trace = data.get("trace", data)
    rows = samples(trace)
    for obj in (data, trace, meta or {}):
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
            if t < ends.get(axis, 0):
                overlaps.append(dict(axis=axis, ms=t, early_ms=ends[axis]-t))
            ends[axis] = t+duration
            targets += 1
    if not targets or targets == len(fixes):
        issues.append("缺运动指令")
    if any(obj.get("truncated") or obj.get("dropped") or obj.get("complete") is False
           for obj in (data, trace)):
        issues.append("轨迹截断")
    stages = []
    for i, check in enumerate(checks):
        stage = {f"{a:03}": endpoint(check.get(a, []), a, nominal) for a in range(6)}
        missing = [k for k, v in stage.items() if v["median"] is None]
        if missing:
            issues.append(f"第 {i+1} 次终点缺有效三读 " + ",".join(missing))
        stages.append(stage)
    aborted = any(obj.get("bad") or obj.get("aborted") or obj.get("estop")
                  or obj.get("status") in ("failed", "aborted", "stopped")
                  for obj in (data, trace, meta or {}))
    if aborted:
        issues.append("记录标记中止或失败")
    axes = stages[-1]
    for key, value in axes.items():
        value["fixes"] = [f for f in fixes if f["axis"] == int(key)]
    return dict(file=name, **tags, completed=not issues, issues=sorted(set(issues)),
                status="中止" if aborted else "不完整" if issues else "运动完成",
                targets=targets, endpoint_reads=reads, overlaps=overlaps, timing_ok=not overlaps,
                fix_rounds=len(checks)-1, fixes=fixes, stages=stages, axes=axes,
                within=all(v["within"] for v in axes.values()) if not issues else None)


def summarize(runs):
    buckets, unpaired = {}, []
    for r in runs:
        if not r["completed"] or r["group"] not in GROUPS or r["pair"] is None:
            unpaired.append(r["file"])
            continue
        block = buckets.setdefault(str(r["pair"]), {})
        require(r["group"] not in block, f"重复配对 {r['pair']} {r['group']}")
        block[r["group"]] = r
    pairs = sorted(k for k, b in buckets.items() if len(b) == 2)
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
        lines.append(f"- {r['file']} {r['status']}，残差 {errors}，容差内 {r['within']}，"
                     f"补发 {r['fix_rounds']} 轮，同轴重叠 {len(r['overlaps'])} 条。{'、'.join(r['issues'])}")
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
            key = (index.parent/row["file"]).resolve()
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
                    row.update(issues="、".join(r["issues"]), overlaps=len(r["overlaps"]))
                    for key, values in r["axes"].items():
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
