"""只读复核 E1 单批，导出各轴两遍中位曲线与线性拟合诊断。"""
import argparse
import csv
from datetime import datetime, timedelta
import json
import math
from pathlib import Path
from statistics import linear_regression, median
import sys
import tempfile

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import axis_bias
from experiments.analysis import common, e1
from experiments.analysis.common import require
from experiments.validate_run import validate

ROOT = common.BASE.parent


def from_runs(folder):
    rows = []
    for path in sorted(folder.iterdir()):
        if not path.is_dir():
            continue
        issues = validate(path, "E1")
        require(not issues, f"{path.name} 合同错误 " + "、".join(issues))
        r = common.load(path, "E1")
        row, = e1.measure(r)
        rows.append(dict(row, run_id=path.name, batch=r.tags["batch"], condition=r.tags["condition"],
                         commit=r.meta["commit"], synthetic=r.tags.get("synthetic", False)))
    return rows


def from_csv(path):
    rows = []
    with path.open(encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        require(reader.fieldnames and len(set(reader.fieldnames)) == len(reader.fieldnames), "CSV 表头为空或重复")
        required = {"run_id", "batch", "condition", "commit", "started", "status", "axis",
                    "direction", "sweep", "target_p", "start_p", "measured_p", "bias_p", "span_p"}
        require(required <= set(reader.fieldnames), "CSV 缺少 E1 必需列")
        for row in reader:
            require(row["status"] == "有效" and None not in row and None not in row.values(), "CSV 含无效运行、缺失或多余字段")
            for name in ("axis", "direction", "sweep", "target_p", "start_p", "measured_p", "bias_p", "span_p"):
                row[name] = int(row[name])
            p, start, measured = map(common.pulse, (row["target_p"], row["start_p"], row["measured_p"]))
            require(row["axis"] in range(6) and row["direction"] in e1.DIRECTIONS
                    and row["sweep"] in e1.SWEEPS and (p-start)*row["direction"] > 0
                    and measured-p == row["bias_p"] and 0 <= row["span_p"] <= e1.STABLE_P,
                    "CSV 轴、方向、起点、偏置或极差不符")
            require(datetime.fromisoformat(row["started"]).utcoffset() == timedelta(0),
                    "CSV 起始时刻须为 UTC")
            row["synthetic"] = None  # 原表没有此列，不能据此证明实测来源。
            rows.append(row)
    return rows


def summarize(rows):
    require(rows, "没有 E1 运行")
    require(all(r[k].strip() for r in rows for k in ("run_id", "batch", "condition", "commit")),
            "缺运行编号、批次、工况或版本")
    require(len({r["run_id"] for r in rows}) == len(rows), "重复运行编号")
    common.same(rows, "batch", "commit", "synthetic")
    # 统一 UTC 表示，避免带不同小数精度的时间字符串按字典序错排。
    for row in rows:
        row["started"] = datetime.fromisoformat(row["started"]).isoformat(timespec="microseconds")
    require(len({(r["axis"], r["started"]) for r in rows}) == len(rows), "同轴起始时刻重复")
    ok, detail = e1.evaluate(rows)
    require(ok, detail)
    axes, summary, fits = {}, [], {}
    for axis in sorted({r["axis"] for r in rows}):
        part = [r for r in rows if r["axis"] == axis]
        key = f"{axis:03}"
        grid = sorted({r["target_p"] for r in part})
        curve = axes[key] = dict(range=[grid[0], grid[-1]], targets=grid,
                                 coverage=len(part), condition=part[0]["condition"])
        fits[key] = {}
        for sign, name in [(1, "bias_pos"), (-1, "bias_neg")]:
            bias = curve[name] = []
            for p in grid:
                a, b = [r for r in part if r["direction"] == sign and r["target_p"] == p]
                measured = median([a["measured_p"], b["measured_p"]])
                bias.append(measured-p)
                summary.append(dict(axis=key, target_p=p, direction=sign, measured_p=measured,
                                    bias_p=measured-p, repeat_p=a["repeat_p"], backlash_p=a["backlash_p"]))
            slope, intercept = linear_regression(grid, bias)
            errors = [v-(slope*p+intercept) for p, v in zip(grid, bias)]
            fits[key][name] = dict(a=slope, b=intercept, max_abs_p=max(map(abs, errors)),
                                   rms_p=math.sqrt(sum(x*x for x in errors)/len(errors)))
    source = dict(runs=len(rows), batch=rows[0]["batch"], commit=rows[0]["commit"],
                  synthetic=rows[0]["synthetic"])
    table = axis_bias.validate(dict(schema=1, source=source, axes=axes))
    return summary, table, fits, detail


def plot(dest, key, curve):
    x = curve["targets"]
    pos, neg = curve["bias_pos"], curve["bias_neg"]
    for kind, title, series in [
            ("bias", "方向偏置", [("+1", pos, "#15679a"), ("−1", neg, "#ae4d12")]),
            ("backlash", "回差", [("正减反", [a-b for a, b in zip(pos, neg)], "#146c54")])]:
        scale = max(1, math.ceil(max(abs(y) for _, values, _ in series for y in values)))
        svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="720" height="310">',
               '<rect width="100%" height="100%" fill="white"/>',
               f'<text x="20" y="24">{key} 轴 · {title} (P)</text>',
               '<path d="M70 45V245M70 145H675" stroke="black" fill="none"/>']
        for y, v in [(45, scale), (145, 0), (245, -scale)]:
            svg.append(f'<text x="56" y="{y+5}" text-anchor="end">{v}</text>')
        px = [70+605*(p-x[0])/(x[-1]-x[0]) for p in x]
        for at, p in zip(px, x):
            svg.append(f'<text x="{at:.1f}" y="270" text-anchor="middle">{p}</text>')
        for i, (label, values, color) in enumerate(series):
            points = " ".join(f"{u:.1f},{145-100*v/scale:.2f}" for u, v in zip(px, values))
            svg.append(f'<polyline points="{points}" stroke="{color}" stroke-width="2" fill="none"/>')
            svg.append(f'<text x="{510+85*i}" y="24" fill="{color}">{label}</text>')
        svg += ['<text x="320" y="299">目标 (P)</text>', '</svg>']
        (dest/f"{key}_{kind}.svg").write_text("\n".join(svg), encoding="utf8")


def analyze(out, *, runs=None, csv_path=None):
    dest = out.resolve()
    require(any(base.resolve() in dest.parents for base in (ROOT/"logs", Path(tempfile.gettempdir()))),
            "仅允许写入 logs/ 或临时目录")
    require(not dest.exists(), "报告目录已存在，拒绝覆盖")
    require((runs is None) != (csv_path is None), "仅可指定一种输入")
    if runs is not None:
        require(runs.resolve() not in dest.parents, "报告不可写进原始运行目录")
    rows = from_runs(runs) if runs is not None else from_csv(csv_path)
    records, table, fits, detail = summarize(rows)
    source = table["source"]
    source["input"] = "runs" if runs else "csv"
    source["run_ids"] = sorted(r["run_id"] for r in rows)
    provenance = ("CSV 仅复核汇总字段，原始时序和合成标记须另核。" if csv_path else
                  "合成数据，仅供测试。" if source["synthetic"] else "已逐目录复核 E1 合同。")
    dest.mkdir(parents=True, exist_ok=False)
    with (dest/"summary.csv").open("x", encoding="utf8", newline="") as f:
        writer = csv.DictWriter(f, list(records[0]))
        writer.writeheader()
        writer.writerows(records)
    (dest/"bias_table.json").write_text(json.dumps(table, ensure_ascii=False, indent=2), encoding="utf8")
    lines = ["# E1 静态偏置", "", provenance, "", detail, "",
             "逐点取同向两遍回读中位数，复测差为两遍绝对差，回差为正减反。单位均为 P。",
             "一阶最小二乘 bias = a × target + b 只描述趋势，不能解释死区或动态误差。反解用分段表，禁止外推。"]
    for key, curve in table["axes"].items():
        plot(dest, key, curve)
        lines += ["", f"## {key} 轴", "", f"![偏置]({key}_bias.svg) ![回差]({key}_backlash.svg)", ""]
        for name, fit in fits[key].items():
            lines.append(f"* {name}　a={fit['a']:.6g}，b={fit['b']:.6g}，"
                         f"最大绝对残差 {fit['max_abs_p']:.4g} P，RMS {fit['rms_p']:.4g} P")
        lines += ["", "|目标|方向|回读|偏置|复测差|回差|", "|---:|---:|---:|---:|---:|---:|"]
        for r in records:
            if r["axis"] == key:
                lines.append("|" + "|".join(str(v) for v in list(r.values())[1:]) + "|")
    (dest/"report.md").write_text("\n".join(lines)+"\n", encoding="utf8")
    return dict(out=str(dest), runs=len(rows), synthetic=source["synthetic"], fits=fits,
                ranges={k: v["range"] for k, v in table["axes"].items()})


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--runs", type=Path)
    source.add_argument("--csv", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args(argv)
    try:
        result = analyze(args.out, runs=args.runs, csv_path=args.csv)
        print(json.dumps(result, ensure_ascii=False) if args.json else
              f"已导出 {result['runs']} 个停点的补充分析至 {args.out}，仅限覆盖区内使用")
        return 0
    except (ValueError, OSError, TypeError, KeyError, AttributeError, OverflowError, csv.Error) as exc:
        print(f"E1 分析失败（{exc}）", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
