"""发令完成为零点。段内、段后和未命中分列。"""
from statistics import median

from jibot.config import ACCEL, RATE
from .common import BASE, STABLE_P, analyze, describe, pulse, require, same

DURATIONS = (200, 400, 800, 1350)
PER_DURATION, DROP_P, TARGET_P, FOLLOW_MS = 5, 5, 5, 2000


def measure(r):
    cmd, = r.commands
    t, d, target = cmd["t_ms"], cmd["duration_ms"], cmd["p"]
    start = pulse(r.tags["start_p"])
    require(cmd["kind"] == "target" and cmd["axis"] == 2 and d in DURATIONS
            and start-target > DROP_P, "步长或发令不符合方案")
    shortest = min(DURATIONS)/1000
    require(start-target <= min(RATE[2]*shortest, ACCEL[2]*shortest**2/2), "步长超过最短段限值")
    all_reads = [e for e in r.reads if e["axis"] == 2 and e["seq"] > cmd["seq"]]
    valid = [(e["t_ms"]-t, e["p"]) for e in all_reads if e["p"] is not None]
    require(valid and valid[0][0] < d and valid[-1][0] <= d+FOLLOW_MS, "缺段内首读或观察超时")
    first, ref = valid[0]
    hit = next((ms for ms, p in valid if ref-p >= DROP_P), None)
    settled = None
    for i in range(2, len(all_reads)):
        triple = [e["p"] for e in all_reads[i-2:i+1]]
        if (None not in triple and max(triple)-min(triple) <= STABLE_P
                and all(abs(p-target) <= TARGET_P for p in triple)):
            settled = all_reads[i]["t_ms"]-t
            break
    require(settled is not None and valid[-1][0] >= d, "未停稳或观测不足")
    return [dict(start_p=start, target_p=target, duration_ms=d, sent_ms=t, first_ms=first,
                 first_p=ref, drop5_ms=hit if hit is not None and hit < d else None,
                 late_ms=hit if hit is not None and hit >= d else None,
                 censored=hit is None or hit >= d, settled_ms=settled,
                 timeouts=len(all_reads)-len(valid), median_gap_ms=median(
                     b[0]-a[0] for a, b in zip(valid, valid[1:])), started=r.meta["started_at"])]


def evaluate(rows):
    same(rows, "condition", "start_p", "target_p")
    parts = []
    for d in DURATIONS:
        group = [r for r in rows if r["duration_ms"] == d]
        hits = [r["drop5_ms"] for r in group if not r["censored"]]
        require(len(group) == PER_DURATION, "每个时长须恰有五次有效运行")
        parts.append(f"T={d} ms 段内命中 {len(hits)/len(group):.0%}，删失 {1-len(hits)/len(group):.0%}，"
                     f"迟到 {sum(r['late_ms'] is not None for r in group)} 次，命中延迟 ms {describe(hits)}")
    order = sorted(rows, key=lambda r: r["started"])
    require(all(a["duration_ms"] != b["duration_ms"] for a, b in zip(order, order[1:])), "未交错")
    return True, "。".join(parts) + "。仅判采集完整性，不据此放行固件"


def run(base=BASE):
    return analyze("E2", "E2_latency", measure, evaluate, base)


if __name__ == "__main__":
    print(run()[1])
