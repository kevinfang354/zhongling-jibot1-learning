"""离线拆分 native-trace 的运动段、终点回读与补发轮次。"""
import argparse
import json
from pathlib import Path
from statistics import median
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from jibot.protocol import AXIS_TOLERANCE

COLUMNS = ["elapsed_ms", "kind", "axis", "pulse", "duration_ms"]


def samples(data):
    if not isinstance(data, dict) or data.get("columns") != COLUMNS or not isinstance(data.get("samples"), list):
        raise ValueError("需要 native-trace 的 columns 和 samples")
    rows = []
    last = 0
    for row in data["samples"]:
        if not isinstance(row, list) or len(row) != 5:
            raise ValueError("样本须为五列")
        t, kind, axis, p, d = row
        if (type(t) is not int or t < last or type(axis) is not int or not 0 <= axis < 6
                or kind not in ("target", "read", "endpoint", "fix")
                or (p is not None and (type(p) is not int or not 500 <= p <= 2500))
                or (kind in ("target", "fix") and (p is None or type(d) is not int or not 0 < d <= 9999))):
            raise ValueError(f"无效样本 {row}")
        rows.append(row)
        last = t
    return rows


def split_trace(rows):
    """旧版未记 finish。仅将运动结束且静默超过复核等待时间后的目标识别为补发。"""
    motion, checks, rounds = [], [], []
    end = None
    explicit = any(r[1] in ("endpoint", "fix") for r in rows)
    for row in rows:
        t, kind, axis, p, d = row
        if kind in ("target", "fix"):
            if (checks or rounds or kind == "fix" or
                    (not explicit and end is not None and t >= end + 450 and t - motion[-1][0] >= 450)):
                if not rounds or rounds[-1][1] or t - rounds[-1][0][-1][0] > 60:
                    rounds.append(([], []))
                rounds[-1][0].append(row)
                continue
            end = max(end or 0, t + d)
        if rounds:
            rounds[-1][1].append(row)
        elif kind == "endpoint" or checks:
            checks.append(row)
        else:
            motion.append(row)
    if end is None:
        raise ValueError("缺少运动目标")
    return motion, checks, rounds


def segment(rows, axis, tail=False):
    reads = [[t, p] for t, k, a, p, _ in rows if a == axis and k in ("read", "endpoint") and p is not None]
    if tail:
        reads = reads[-3:]
    values = [p for _, p in reads]
    mid = median(values) if values else None
    return dict(reads=reads, min=min(values, default=None), median=mid, max=max(values, default=None),
                outliers=[r for r in reads if len(reads) >= 3 and abs(r[1]-mid) >= 20])


def analyze(data):
    motion, checks, rounds = split_trace(samples(data))
    targets = {a: p for _, k, a, p, _ in motion if k == "target"}
    result = {}
    for axis in range(6):
        goal = targets.get(axis)
        before = segment(checks or motion, axis, not checks)
        previous = before["median"]
        frames = []
        for commands, after in rounds:
            post = segment(after, axis)
            current = post["median"]
            for t, _, a, pulse, duration in commands:
                if a != axis:
                    continue
                delta = current - previous if None not in (current, previous) else None
                residual = current - goal if None not in (current, goal) else None
                verdict = ("缺回读" if delta is None else "几乎无响应" if abs(delta) < 3 else "有响应")
                frames.append(dict(axis=a, ms=t, pulse=pulse, duration_ms=duration, after=post,
                                   delta=delta, residual=residual, verdict=verdict))
            previous = current
        error = previous - goal if None not in (previous, goal) else None
        verdict = "无法判定" if error is None else ("超限" if abs(error) > AXIS_TOLERANCE[axis] else "容差内")
        result[f"{axis:03d}"] = dict(target=goal, before=before, frames=frames,
                                   after=[segment(r, axis) for _, r in rounds], residual=error, verdict=verdict)
    return dict(source="终点复核" if checks else "仅运动尾部末三读，非终点复核",
                status=f"补发 {len(rounds)} 轮" if rounds else "没有补发帧", axes=result)


def render(report):
    yield report["source"] + "，" + report["status"]
    for name, axis in report["axes"].items():
        b = axis["before"]
        yield (f"{name} 目标 {axis['target']} 前读最小/中位/最大 {b['min']}/{b['median']}/{b['max']} "
               f"离群 {b['outliers']} 残差 {axis['residual']} {axis['verdict']}")
        for frame in axis["frames"]:
            yield (f"  {frame['ms']}ms {name}→{frame['pulse']}/{frame['duration_ms']}ms "
                   f"Δ {frame['delta']} 残差 {frame['residual']} {frame['verdict']}")
        for n, post in enumerate(axis["after"], 1):
            yield f"  第{n}轮后 [ms,P] {post['reads']} 离群 {post['outliers']}"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args(argv)
    try:
        report = analyze(json.loads(args.trace.read_text(encoding="utf-8-sig")))
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(report, ensure_ascii=False) if args.json else "\n".join(render(report)))


if __name__ == "__main__":
    main()
