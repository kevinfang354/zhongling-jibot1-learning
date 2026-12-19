"""只接受同步侧视的预指定运动窗，不把 IPQ 当作响应。"""
import re
from jibot.protocol import _checked
from .common import BASE, analyze, compare, endpoint, flags, number, require, same

GROUPS, N, PRIMARY = ("G", "E"), 10, "stall_ms"
ACK = {"G": "@IPGO!", "E": "@IPEGO!"}
RULE_FIELDS = ("span_px", "min_pause_ms", "max_gap_ms")


def stalls(windows, rule):
    span, minimum, gap = (number(rule[k]) for k in RULE_FIELDS)
    require(span >= 0 and minimum > gap > 0 and windows, "视频阈值无效或缺运动窗")
    total, end = 0, -1
    for window in windows:
        start, stop = number(window["start_ms"]), number(window["end_ms"])
        frames = [(number(t), number(x)) for t, x in window["samples"]]
        require(start >= end and stop > start and len(frames) >= 2
                and frames[0][0] == start and frames[-1][0] == stop
                and all(0 < b[0]-a[0] <= gap for a, b in zip(frames, frames[1:])),
                "时间窗重叠、未覆盖边界或丢帧")
        end = stop
        left, counted = 0, start
        for right, (t, _) in enumerate(frames):
            while True:
                values = [x for _, x in frames[left:right+1]]
                if max(values)-min(values) <= span:
                    break
                left += 1
            begin = frames[left][0]
            if t-begin >= minimum:
                total += t-max(begin, counted)
                counted = t
    return total


def measure(r):
    group = r.tags["group"]
    require(group in ACK and r.meta["ipv"].strip() == "@IPV2!" and r.tags["firmware_sha256"]
            and r.summary["start_ack"].strip() == ACK[group], "固件或启动模式无证据")
    require(re.fullmatch("[a-f0-9]{64}", r.tags["firmware_sha256"]), "缺镜像摘要")
    starts = [e["frame"] for e in r.commands if e["kind"] == "packet"
              and e["frame"].startswith(("$IPG", "$IPE")) and e["frame"] != "$IPEV!"]
    require(len(starts) == 1 and starts[0].startswith("$IP"+group)
            and re.fullmatch(r"\$IP[GE][0-9A-F]{4}\*[0-9A-F]{4}!", starts[0])
            and _checked(starts[0][:8].encode()) == starts[0].encode(), "启动帧不符")
    if group == "E":
        require(r.summary["ipev"].strip() == "@IPE1!", "缺实验镜像回包")
    flags(r.summary, "lease_ok", "no_late_abort", "estop_verified", "no_extra_compensation")
    flags(r.vision, "synchronized", "fixed_view")
    rule = r.tags["stall_rule"]
    flags(rule, "frozen")
    require(r.vision["source"] == "side_video", "缺独立响应")
    windows = r.vision["windows"]
    times = [[w["start_ms"], w["end_ms"]] for w in windows]
    require(times == rule["windows_ms"], "运动窗不匹配")
    return [dict(endpoint(r), group=group, pair=r.tags["pair"], nominal=r.summary["nominal_p"],
                 firmware=r.tags["firmware_sha256"], stall_rule=rule, stall_ms=stalls(windows, rule))]


def evaluate(rows):
    for group in GROUPS:
        same([r for r in rows if r["group"] == group], "firmware")
    require(len({r["firmware"] for r in rows}) == 2, "须区分两份镜像")
    return compare(rows, GROUPS, N, PRIMARY)


def run(base=BASE):
    return analyze("E5", "E5_firmware", measure, evaluate, base)


if __name__ == "__main__":
    print(run()[1])
