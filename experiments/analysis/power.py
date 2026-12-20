"""历史尺度下的设计敏感性模拟，不能推断实机效果。"""
import argparse
import csv
from math import comb, sqrt
from pathlib import Path
from statistics import stdev

import numpy as np

from . import e1, e2, e3, e5
from .common import BASE, BOOTSTRAPS, SEED, require

REPEATS = 10000
LABEL = "assumption-based simulation, synthetic"


def paired_limits(n):
    """达到双侧符号检验显著且区间在负侧所需的标准化改善量（连续无并列）。"""
    critical = next(k for k in range(n//2+1, n+1)
                    if 2*sum(comb(n, j) for j in range(n-k+1))/2**n < .05)
    # 按差值升序重抽秩。若 bootstrap 中间较大秩的上界已达标，
    # 两个中间值的平均也必达标，联合检出仅由更严格的符号检验决定。
    indices = np.random.default_rng(SEED).choice(n, size=(BOOTSTRAPS, n))
    upper = np.partition(indices, n//2, axis=1)[:, n//2]
    require(np.percentile(upper, 97.5, method="higher") < critical,
            "此样本量需直接计算 bootstrap 区间")
    noise = np.random.default_rng(SEED).standard_normal((REPEATS, n))
    return np.sort(noise, axis=1)[:, critical-1]


def read(name):
    with (BASE/"tables"/(name+".csv")).open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def simulate():
    endpoints, holdout, response = map(read, ("endpoints", "holdout", "response"))
    scales = [
        ("holdout.csv 预测残差 error", stdev(float(r["error"]) for r in holdout)),
        ("endpoints.csv 002 绝对终差 abs(error)", stdev(abs(float(r["error"])) for r in endpoints)),
    ]
    rows = []

    def emit(exp, metric, n, unit, source, probability, sd="", effect="", duration="", minimum=""):
        rows.append(dict(性质=LABEL, 实验=exp, 指标=metric, n=n, 单位=unit, 单次SD=sd,
                         改善量=effect, T_ms=duration, 概率=round(float(probability), 6),
                         最小80效应=minimum, 种子=SEED, 重复=REPEATS, 来源=source))

    noise = np.random.default_rng(SEED).standard_normal((REPEATS, max(e1.GRID), 2))
    for name, sd in scales:
        source = f"E0 {name} 样本SD，假设两遍独立正态"
        passed = np.abs(noise[:, :, 0]-noise[:, :, 1])*sd <= e1.REPEAT_P
        for n in (1, *e1.GRID):
            emit("E1", "同向两遍各点差均≤5 P", n, "P", source, passed[:, :n].all(axis=1).mean(), sd)

    # 同行重抽保留从写完到首读、再到命中的联合时序，不二次叠加轮询延迟。
    pairs = np.array([(float(r["first_ms"]), float(r["drop5_ms"]) if r["drop5_ms"] else np.inf)
                      for r in response])
    draws = np.random.default_rng(SEED).choice(pairs, size=(REPEATS, e2.PER_DURATION), axis=0)
    source = "E0 response.csv 首读与下降延迟同行重抽，假设原删失在各T均不命中"
    for duration in e2.DURATIONS:
        hits = (draws[:, :, 0] < duration) & (draws[:, :, 1] < duration)
        for metric, p in [("单次段内下降≥5 P", hits.mean()), ("五次中至少三次命中", (hits.sum(axis=1) >= 3).mean())]:
            emit("E2", metric, e2.PER_DURATION, "ms", source, p, duration=duration)

    delays = [(f"response.csv {key} 非空延迟", stdev(float(r[key]) for r in response if r[key]))
              for key in ("first_ms", "drop5_ms")]
    for exp, n, unit, scenarios in [("E3", e3.N, "P", scales), ("E5 暂缓", e5.N, "ms", delays)]:
        limits = paired_limits(n)
        for name, sd in scenarios:
            required = limits * sqrt(2)*sd
            minimum = int(np.floor(np.sort(required)[int(.8*REPEATS)-1]))+1
            source = f"E0 {name} 样本SD，假设独立正态差模型"
            if exp.startswith("E5"):
                source += "，仅作时长尺度代理，无视频先验"
            grid = sorted({0, minimum-1, minimum, *(round(minimum*k/4) for k in range(1, 7))})
            for effect in grid:
                emit(exp, "配对改善联合检出", n, unit, source, np.mean(required < effect), sd, effect,
                     minimum=minimum)
    return rows, pairs

def run(dest=BASE.parent):
    rows, pairs = simulate()
    table, reviews = dest/"experiments/tables", dest/"docs/reviews"
    table.mkdir(parents=True, exist_ok=True)
    reviews.mkdir(parents=True, exist_ok=True)
    with (table/"C2_power.csv").open("w", encoding="utf8", newline="") as f:
        w = csv.DictWriter(f, rows[0], lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    lines = ["# C2 样本量与检出能力", "", LABEL, "",
             f"每个情景重复 {REPEATS} 次，种子 {SEED}。E1 的 n 为每方向点数，E2 为每种时长次数，"
             "E3 与 E5 为配对数。空格表示不适用。详见 [CSV](C2_power.csv)。", "",
             "|实验|指标|n|单位|单次 SD|改善量|T ms|概率|80% 最小整数效应|来源|",
             "|---|---|---|---|---|---|---|---|---|---|"]
    summary = []
    for r in rows:
        sd = f"{r['单次SD']:.3f}" if r["单次SD"] != "" else ""
        lines.append(f"|{r['实验']}|{r['指标']}|{r['n']}|{r['单位']}|{sd}|{r['改善量']}|"
                     f"{r['T_ms']}|{r['概率']:.2%}|{r['最小80效应']}|{r['来源']}|")
        if r["改善量"] != "" and r["改善量"] == r["最小80效应"]:
            summary.append(f"- {r['实验']}，{r['来源']}，单次 SD {sd} {r['单位']}，"
                           f"80% 检出至少需 {r['改善量']} {r['单位']}。")
    (table/"C2_power.md").write_text("\n".join(lines)+"\n", encoding="utf8", newline="\n")
    report = f"""# 样本量与检出能力

{LABEL}

[分情景概率和来源](../../experiments/tables/C2_power.md)由历史 E0 表重建。
种子 {SEED}，每情景 {REPEATS} 次。仅作设计敏感性分析，不能充当实测结论或更改预注册判据。

## 先验与假设

- E1 以 holdout.csv 的留一预测残差及 endpoints.csv 的 002 绝对终差分别计算样本 SD。
  前者有共享训练数据，后者混入不同指令偏置，均不能识别纯复测噪声。假设各停点、各遍的
  稳态中位数误差独立同分布且正态。逐点及整方向报告两遍差的绝对值均不超过 {e1.REPEAT_P} P 的概率，
  未模拟三读稳定性和整条曲线单调性。
- E2 从 response.csv 的 {len(pairs)} 个段等权重抽，每个 T 抽 {e2.PER_DURATION} 次。
  首读与相对首读下降至少 {e2.DROP_P} P 的时刻均相对写完，严格早于 T 才计命中。
  原删失 {np.isinf(pairs[:, 1]).sum()} 段在各 T 仍算未命中，可能低估长窗覆盖。
  假设历史联合延迟可迁移，不拟合时长因果关系，忽略同轮相关和步长混杂。多数命中仅作描述。
- E3 用上述两种 P 尺度。E5 没有侧视疑停样本，仅借首读和非空命中延迟的样本 SD 做敏感性扫描。
  命中有选择偏差，这些 SD 不能估计视频测量噪声或真实疑停分布。E5 暂缓。

## 配对检出

直接对试验减对照的绝对终差差值或累计疑停时长差值建模。假设组内单次尺度相同，组间独立，
配对差为连续正态，均值为负的改善量，SD 为单次 SD 乘 √2。忽略整 P 量化、并列、边界与缺对。
固定同一批随机差值沿改善方向平移。按 common.paired_effect 的双侧精确符号检验 p<0.05，
同时要求配对中位差百分位 95% bootstrap CI 完全在负侧。按升序整对重抽 {BOOTSTRAPS} 次，
程序核查中位数的较大中间秩的 97.5% 上界仍在显著所需的负差个数以内，
所以在该连续模型中满足符号条件就同时满足区间条件。以联合检出所需改善量的第 80 百分位秩
求严格超过它的最小整数，表内同时展示前一整数。精确检验有离散跳变，不能保证任意相邻样本量功效递增。

{chr(10).join(summary)}

这是主指标的检出能力，未计组中位数、其他轴、失败和安全否决条件。显著性也不能替代批次验收。
"""
    (reviews/"样本量与检出能力.md").write_text(report, encoding="utf8", newline="\n")
    return rows


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=BASE.parent)
    run(parser.parse_args().out)
