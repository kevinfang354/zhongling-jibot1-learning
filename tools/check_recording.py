"""离线体检示教录制，只读原件。"""
import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE))
import smooth_motion as sm
from tools.offline_report import output_path, read_json


def read_recording(path):
    try:
        data = read_json(path)
    except json.JSONDecodeError as exc:
        raise ValueError(f"录制 JSON 无法解析，第 {exc.lineno} 行") from exc
    if isinstance(data, list):
        data = {"points": data}
    if not isinstance(data, dict) or not isinstance(data.get("points"), list) or len(data["points"]) < 2:
        raise ValueError("录制 points 至少需要两个采样点")
    for i, row in enumerate(data["points"]):
        if (not isinstance(row, list) or len(row) != 2 or type(row[0]) not in (int, float)
                or not 0 <= row[0] <= sys.float_info.max or not isinstance(row[1], list)
                or len(row[1]) != sm.AXES or any(type(x) is not int or not 500 <= x <= 2500 for x in row[1])):
            raise ValueError(f"第 {i+1} 点须含非负时间和六轴 500–2500 整数脉冲")
    return data


def swings(t, raw, strokes):
    for number, (a, b) in enumerate(strokes, 1):
        for axis in range(sm.AXES):
            q = raw[a:b+1, axis]
            delta = np.diff(q)
            direction = np.sign(q[-1] - q[0])
            if not direction:
                direction = np.sign(q[np.argmax(np.abs(q - q[0]))] - q[0])

            def event(kind, start, end):
                return dict(stroke=number, axis=axis, kind=kind, start_ms=float(t[a+start]),
                            end_ms=float(t[a+end]), amplitude_p=float(np.ptp(q[start:end+1])))

            damped = set()
            for i in range(len(delta)-2):
                x, y, z = delta[i:i+3]
                if x*y < 0 and y*z < 0 and abs(x) > abs(y) > abs(z) >= 4:
                    yield event("阻尼回摆", i, i+3)
                    damped.update(range(i, i+3))
            i = 0
            while i < len(delta):
                if delta[i]*direction >= 0:
                    i += 1
                    continue
                start = i
                while i < len(delta) and delta[i]*direction < 0:
                    i += 1
                if abs(q[i]-q[start]) >= 4 and damped.isdisjoint(range(start, i)):
                    yield event("反向", start, i)


def analyze(points, spike_p=12):
    if not math.isfinite(spike_p) or spike_p <= 0:
        raise ValueError("偏移阈值须为有限正数")
    t, _, strokes = sm.clean(points)
    raw = np.asarray([p[1] for p in points], float)
    dt = np.diff(t)
    ranges = list(sm.static_ranges(raw))
    holds = [dict(start_ms=float(t[a]), end_ms=float(t[b]), duration_ms=float(t[b]-t[a]),
                  noise_p=np.ptp(raw[a:b+1], axis=0).tolist()) for a, b in ranges]
    spikes = list(sm.spike_candidates(t, raw, strokes, spike_p, ranges))
    returns = list(swings(t, raw, strokes))
    count = len({s["index"] for s in spikes}) + len(returns)
    return dict(points=len(t), duration_ms=float(t[-1]-t[0]),
                dt_ms=dict(min=float(dt.min()), median=float(np.median(dt)), max=float(dt.max())),
                travel_p=np.abs(np.diff(raw, axis=0)).sum(axis=0).tolist(),
                holds=holds, longest_hold_ms=max((h["duration_ms"] for h in holds), default=0),
                noise_p=[max((h["noise_p"][i] for h in holds), default=0) for i in range(sm.AXES)],
                strokes=strokes, spike_p=spike_p, spikes=spikes, swings=returns,
                candidate_count=count, conclusion=f"候选 {count} 处" if count else "干净")


def render(r):
    dt = r["dt_ms"]
    yield f"{r['source']}  {r['conclusion']}"
    yield (f"{r['points']} 点，时长 {r['duration_ms']:g} ms，间隔最小/中位/最大 "
           f"{dt['min']:g}/{dt['median']:g}/{dt['max']:g} ms，运动 {len(r['strokes'])} 段，"
           f"静置 {len(r['holds'])} 段，最长 {r['longest_hold_ms']:g} ms")
    yield "轴号 | 总行程 P | 静置最大极差 P"
    for axis, (travel, noise) in enumerate(zip(r["travel_p"], r["noise_p"])):
        yield f"{axis:03d} | {travel:g} | {noise:g}"
    yield f"疑似偏移（局部中位数窗口残差 ≥{r['spike_p']:g} P，按点计）"
    yield "段 | 时间 ms | 轴号 | 原值 P | 基准 P | 残差 P"
    for s in r["spikes"]:
        yield (f"{s['stroke']} | {s['ms']:g} | {s['axis']:03d} | {s['raw']:g} | "
               f"{s['baseline']:.2f} | {s['deviation_p']:.2f}")
    yield "段 | 时间 ms | 轴号 | 类型 | 峰谷幅度 P"
    for s in r["swings"]:
        yield (f"{s['stroke']} | {s['start_ms']:g}–{s['end_ms']:g} | {s['axis']:03d} | "
               f"{s['kind']} | {s['amplitude_p']:g}")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", nargs="?", type=Path, default=BASE / "teach_recording.json")
    parser.add_argument("--spike-p", type=float, default=12)
    parser.add_argument("--json", action="store_true")
    parser.add_argument("--out", type=Path, help="独占新建报告")
    args = parser.parse_args(argv)
    try:
        data = read_recording(args.recording)
        report = dict(source=str(args.recording), **analyze(data["points"], args.spike_p))
        text = json.dumps(report, ensure_ascii=False) if args.json else "\n".join(render(report))
        if args.out:
            dest = output_path(args.out)
            dest.parent.mkdir(parents=True, exist_ok=True)
            with dest.open("x", encoding="utf-8") as f:
                f.write(text + "\n")
        print(text)
        return 0
    except (OSError, ValueError, OverflowError) as exc:
        print(f"录制体检失败（时间须严格递增，脉冲 500–2500 P，报告不得覆盖已有文件）：{exc}",
              file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
