"""E0 回读间隔和随机起始相位下的采样覆盖率。"""
import argparse
from collections import defaultdict
import csv
import json
from math import ceil
from pathlib import Path

import numpy as np

from .common import BASE, SEED, require

REPEATS = 10000
LENGTHS = (20, 50, 100, 150, 200, 300, 500)
MOVING = "002主行程"


def intervals(path):
    axes = defaultdict(list)
    for line in path.read_text("utf8").splitlines():
        row = json.loads(line)
        if row["kind"] == "read" and row["p"] is not None:
            axes[row["axis"]].append((row["t_ms"], row["p"]))
    for j in range(6):
        times, values = zip(*axes[j])
        gaps = np.diff(times)
        require(len(gaps) and np.all(gaps > 0), f"{path} 轴 {j} 间隔无效")
        yield f"{j:03d}", gaps
        if j == 2:
            start, stop = np.median(values[:3]), np.median(values[-3:])
            require(start-stop > 10, "无法定位 002 下行主行程")
            a = next(i for i, p in enumerate(values) if p <= start-5)
            b = next(i for i, p in enumerate(values) if i > a and p <= stop+5)
            yield MOVING, gaps[a:b]


def stats(gaps, threshold):
    p50, p90, p99 = np.percentile(gaps, [50, 90, 99])
    return dict(n=len(gaps), p50_ms=p50, p90_ms=p90, p99_ms=p99, max_ms=max(gaps),
                threshold_ms=threshold, fraction_gt=np.mean(np.asarray(gaps) > threshold))


def arrivals(gaps):
    gaps = np.asarray(gaps, dtype=float)
    require(gaps.size and np.isfinite(gaps).all() and (gaps > 0).all(), "间隔须为有限正值")
    rng = np.random.default_rng(SEED)
    # 在时间轴上随机落点，更可能落入长间隔。
    first = rng.choice(gaps, REPEATS, p=gaps/gaps.sum()) * rng.random(REPEATS)
    rest = rng.choice(gaps, (REPEATS, 2))
    return np.cumsum(np.column_stack((first, rest)), axis=1)


def coverage(gaps):
    for k, times in enumerate(arrivals(gaps).T, 1):
        ordered = np.sort(times)
        yield dict(k=k, **{f"L{p}_ms": ceil(ordered[REPEATS*p//100-1]) for p in (80, 95)},
                   **{f"prob_{length}ms": np.mean(times <= length) for length in LENGTHS})


def analyze(root, threshold, fps):
    pooled = defaultdict(list)
    for path in sorted(root.glob("*/trace.jsonl")):
        for axis, gaps in intervals(path):
            pooled[axis].extend(gaps)
            yield path.parent.name, axis, gaps
    require(pooled, "缺 E0 回读")
    for axis, gaps in pooled.items():
        yield "汇总", axis, gaps
    for rate in fps:
        require(np.isfinite(rate) and rate > 0, "fps 须为有限正值")
        yield "假设恒帧率", f"{rate:g}fps", [1000/rate]

def run(dest=BASE.parent, threshold=100, fps=()):
    require(np.isfinite(threshold) and threshold >= 0, "间隔阈值无效")
    rows = []
    for source, axis, gaps in analyze(BASE/"E0", threshold, fps):
        desc = stats(gaps, threshold)
        for result in coverage(gaps):
            rows.append(dict(run_id=source, axis=axis, **desc, seed=SEED, repeats=REPEATS, **result))
    table, reviews = dest/"experiments/tables", dest/"docs/reviews"
    table.mkdir(parents=True, exist_ok=True)
    reviews.mkdir(parents=True, exist_ok=True)
    with (table/"C3_observability.csv").open("w", encoding="utf8", newline="") as f:
        w = csv.DictWriter(f, rows[0], lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    lines = ["# C3 采样可观测性", "",
             "E0 历史间隔与假设性覆盖概率。L80/L95 是至少采到 k 点所需的最短整数毫秒。"
             "详见 [CSV](C3_observability.csv)，各 k 行共用同一组间隔。", "",
             f"|来源|轴|间隔数|P50 / P90 / P99 / 最大 ms|超过 {threshold:g} ms|"
             "k=1 的 L80 / L95|k=2|k=3|", "|---|---|---|---|---|---|---|---|"]
    for i in range(0, len(rows), 3):
        r = rows[i]
        q = " / ".join(f"{r[k+'_ms']:.2f}" for k in ("p50", "p90", "p99", "max"))
        limits = "|".join(f"{j['L80_ms']} / {j['L95_ms']}" for j in rows[i:i+3])
        lines.append(f"|{r['run_id']}|{r['axis']}|{r['n']}|{q}|{r['fraction_gt']:.2%}|{limits}|")
    (table/"C3_observability.md").write_text("\n".join(lines)+"\n", encoding="utf8", newline="\n")
    moving = [r for r in rows if r["run_id"] == "汇总" and r["axis"] == MOVING]
    summary = "，".join(f"k={r['k']} 需 {r['L80_ms']} / {r['L95_ms']} ms" for r in moving)
    report = f"""# 采样可观测性

002 主行程汇总达到 80% / 95% 采样覆盖的估计下限为{summary}。
这是历史 E0 六轴轮询下的统计推算，不能辨识真实制动或内部延时。E2 须另查首读、下降和删失。

## 取样与假设

只读 experiments/E0/*/trace.jsonl。每轮每轴相邻非空回读作差，跨漏读保留长间隔，不跨轮作差。
主行程用首末各三次有效 002 回读的中位作起终参考，取首次低于起点至少 5 P 至其后首次不高于终点加 5 P 的闭窗。
包含内部缓行与停顿，仅近似下行区间。汇总按间隔合并，分位数线性插值，超过比例用严格大于。

假设停顿起点与采样独立、采样平稳。以间隔长度为权重抽起始间隔，取均匀剩余时间，
再按原经验频数独立有放回抽 k−1 个完整间隔。总等待不超过 L 计覆盖。
固定种子 {SEED}，每组 {REPEATS} 次，共用等待样本扫描 L，所需整数 L 取对应最近秩向上取整。
忽略串行相关、窗沿截断和读数噪声。见[分轮与汇总](../../experiments/tables/C3_observability.md)。

## E5 仍暂缓

可把间隔替换为帧周期 D=1000/fps，用 --fps 扫描理想恒帧率。此时理论覆盖率为
max(0, min(1, L/D−k+1))。derive_e5_rule.py 的候选 min_pause_ms=3D，
理想情况下至少四帧才跨足时长，随机相位还可能少一帧。仅采到三点不足以判疑停。
e5.stalls 另要求帧内投影极差合格、边界覆盖，间隔超过 max_gap_ms=1.5D 整窗无效，
合格区间取并集。须另核同步、缺帧与慢速误报。本分析不产生冻结规则，不能替代预注册。
"""
    (reviews/"采样可观测性.md").write_text(report, encoding="utf8", newline="\n")
    return rows


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--threshold", type=float, default=100)
    parser.add_argument("--fps", type=float, nargs="+", default=[])
    parser.add_argument("--out", type=Path, default=BASE.parent)
    args = parser.parse_args()
    run(args.out, args.threshold, args.fps)
