"""离线比较平滑参数并独占导出派生示教，保留原采样时刻。"""
import argparse
from dataclasses import replace
import json
from pathlib import Path
import sys
import tempfile

import numpy as np

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE))
import smooth_motion as sm
from tools import bench_motion as bench
from tools.check_recording import read_recording


def metrics(points, params):
    _, events, info = sm.plan(points, params)  # 返回前已经过 check_events
    duration = info["duration_ms"]
    start = points[0][1]
    t, q = bench.lane_from_events(start, events, duration)
    stats = bench.motion_stats(t, q)
    return dict(duration_ms=duration, check_events=True,
                max_v=max((s["max_v"] for s in stats.values()), default=0),
                boundary_step=bench.event_boundary_steps(start, events, duration),
                reversals=sum(s["reversals"] for s in stats.values())), q


def deviation(diff):
    errors = np.max(np.abs(diff), axis=1)
    return dict(max_p=float(errors.max()), median_p=float(np.median(errors)))


def progress_samples(q):
    """按命令折线累计弧长对齐，排除静止时长和整体变速的影响。"""
    s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))]
    grid = np.linspace(0, s[-1], 1001)
    return np.column_stack([np.interp(grid, s, axis) for axis in q.T])


def derive(points, params):
    t, poses, strokes, details = sm.prepare_recording(points, params)
    if not strokes:
        raise ValueError("没有可复现的运动")
    raw = np.array([p for _, p in points])
    output = raw.copy()
    motion = np.zeros(len(t), dtype=bool)
    for a, b in strokes:
        motion[a:b+1] = True
    if not details:
        details = [dict(stroke=n, start=a, end=b, before=b-a+1, after=b-a+1,
                        marked=0, candidates=[], skipped="", changes=[], keep=list(range(a, b+1)),
                        fit_skipped="", fit_skipped_points=0)
                   for n, (a, b) in enumerate(strokes, 1)]
    changes = []
    for d in details:
        for hit in d["changes"]:
            output[hit["index"], hit["axis"]] = hit["replacement"]
            changes.append(hit)
        if d["before"] == d["after"]:
            continue
        # 直接删掉路点可能造成 >900 ms 的采样空档。沿原弧长进度回填简化折线。
        for a, b in zip(d["keep"], d["keep"][1:]):
            if b <= a+1:
                continue
            s = np.cumsum(np.linalg.norm(np.diff(poses[a:b+1], axis=0), axis=1))
            if s[-1]:
                u = (s[:-1] / s[-1])[:, None]
                output[a+1:b] = np.rint(poses[a] + u*(poses[b]-poses[a]))
            else:
                output[a+1:b] = poses[a]
    derived = [[row[0], p.tolist()] for row, p in zip(points, output)]
    exported_changes = [dict(index=int(i), ms=float(t[i]), axis=int(axis), raw=int(raw[i, axis]),
                             replacement=int(output[i, axis])) for i, axis in np.argwhere(raw != output)]
    return derived, dict(strokes=details, changes=changes, replaced_points=len({h["index"] for h in changes}),
                         replaced_axes=len(changes), exported_changes=exported_changes,
                         fit_skipped_points=sum(d["fit_skipped_points"] for d in details),
                         deviation=deviation((output-raw)[motion]))


def compare(data, params, reference=None):
    points = data["points"]
    derived, report = derive(points, params)
    base = sm.params_for(params.tier)
    before, original = metrics(points, base)
    after, processed = metrics(points, params)
    exported = before if points == derived else metrics(derived, base)[0]
    report.update(tier=params.tier, robust_p=params.robust_p, fit_p=params.fit_p,
                  before=before, after=after, exported=exported,
                  plan_deviation=deviation(progress_samples(processed)-progress_samples(original)))
    if reference is not None:
        baseline, lane = metrics(reference, base)
        ref = progress_samples(lane)
        report["reference"] = dict(metrics=baseline,
                                   before=deviation(progress_samples(original)-ref),
                                   after=deviation(progress_samples(processed)-ref))
    return dict(data, points=derived), report


def render(r):
    yield f"{r['source']} → {r['out']}  {r['tier']}  去尖峰替换 {r['replaced_points']} 点、{r['replaced_axes']} 轴次"
    for h in r["changes"]:
        yield f"第 {h['stroke']} 段 {h['ms']:g} ms 轴 {h['axis']:03d}  {h['raw']:g} → {h['replacement']} P"
    for d in r["strokes"]:
        yield (f"第 {d['stroke']} 段路点 {d['before']} → {d['after']}，标记 {d['marked']} 点"
               + (f"，整段跳过（{d['skipped']}）" if d["skipped"] else "")
               + (f"，跳过简化（{d['fit_skipped']}），保留候选拟删的 {d['fit_skipped_points']} 点"
                  if d["fit_skipped"] else ""))
    if any(d["before"] != d["after"] for d in r["strokes"]):
        yield "派生文件实际改动（含拟合回填）"
        for h in r["exported_changes"]:
            yield f"{h['ms']:g} ms 轴 {h['axis']:03d}  {h['raw']} → {h['replacement']} P"
    for label, key in [("运动采样", "deviation"), ("命令路径", "plan_deviation")]:
        dev = r[key]
        yield f"{label}偏差最大/中位 {dev['max_p']:.2f}/{dev['median_p']:.2f} P"
    yield "方案 | 时长 ms | 峰速 P/s | 边界台阶 P/s | 换向次数 | 事件校验"
    for label, key in [("原始", "before"), ("开启参数", "after"), ("派生文件按原档", "exported")]:
        m = r[key]
        yield (f"{label} | {m['duration_ms']} | {m['max_v']:.2f} | {m['boundary_step']:.2f} | "
               f"{m['reversals']} | 通过")
    if "reference" in r:
        ref = r["reference"]
        yield f"对照参考命令路径的最大偏差 {ref['before']['max_p']:.2f} → {ref['after']['max_p']:.2f} P"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", nargs="?", type=Path, default=BASE/"teach_recording.json")
    parser.add_argument("--out", type=Path, required=True, help="logs 或系统临时目录下的新文件")
    parser.add_argument("--robust-p", type=float, default=12)
    parser.add_argument("--fit-p", type=float, default=0)
    parser.add_argument("--tier", choices=sm.TIERS, default="standard")
    parser.add_argument("--reference", type=Path, help="另用干净录制对齐命令路径")
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args(argv)
    try:
        path = args.out.resolve()
        if path == args.recording.resolve() or path.exists():
            raise ValueError("禁止覆盖源录制或已有文件")
        if not any(path.is_relative_to(root.resolve()) for root in (BASE/"logs", Path(tempfile.gettempdir()))):
            raise ValueError("请在项目 logs 或系统临时目录下新建派生录制")
        params = replace(sm.params_for(args.tier), robust_p=args.robust_p, fit_p=args.fit_p)
        data = read_recording(args.recording)
        reference = read_recording(args.reference)["points"] if args.reference else None
        derived, report = compare(data, params, reference)
        report.update(source=str(args.recording), out=str(path))
        if reference is not None:
            report["reference"]["source"] = str(args.reference)
        payload = json.dumps(derived, ensure_ascii=False, allow_nan=False)
        path.parent.mkdir(exist_ok=True, parents=True)
        with path.open("x", encoding="utf-8") as f:
            f.write(payload + "\n")
        print(json.dumps(report, ensure_ascii=False) if args.json else "\n".join(render(report)))
        return 0
    except (OSError, ValueError, OverflowError) as exc:
        print(f"录制拟合失败：{exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
