"""用 R15 第三个合成输入隔离底座合并前后的弦偏差。"""
import argparse
from dataclasses import replace
from pathlib import Path
import random
import sys

import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import smooth_motion as sm
from tools import fuzz_planner as fuzz
from tools.offline_report import save


def reproduce():
    seed = 20261221
    rng = random.Random(seed)
    case = [fuzz.generate(rng) for _ in range(3)][-1]
    minimal = fuzz.minimize(case, ("audit_failed", "实际块弦偏差超过 3 P"))
    points = minimal["points"]
    cfg = sm.params_for(minimal["tier"])
    path, events, _ = sm.plan(points, cfg)
    sm.check_events(path[0][1], events, cfg)
    knots = np.array([pose for _, pose in points], float)
    tt, q, _ = sm._stroke_trajectory(knots, cfg)
    grid = sm._chunk_bounds(tt, q, [0], cfg)

    def chord(a, b):
        i, j = (round(ms/(1000*tt[1])) for ms in (a, b))
        dev = np.abs(q[i:j+1, 0]-np.linspace(q[i, 0], q[j, 0], j-i+1))
        return dict(start_ms=a, end_ms=b, chord_p=float(dev.max()),
                    peak_ms=float(tt[i+dev.argmax()]*1000))

    blocks = []
    last = points[0][1][0]
    for due, ((axis, target, ms),) in events:
        if axis != 0:
            raise ValueError("缩减结果不再是底座单轴")
        # 另算整数目标按实际毫秒时长做直线插值，与采样浮点端点的弦分开。
        times = np.arange(ms+1)
        error = np.interp((due+times)/1000, tt, q[:, 0]) - (last+(target-last)*times/ms)
        blocks.append(dict(**chord(due, due+ms), start_p=last, target_p=target,
                           command_error_p=float(np.abs(error).max())))
        last = target
    controls = []
    for gate in (0, 12, 30):
        params = replace(cfg, bias_table=minimal["table"], bias_gate_p=gate)
        samples, sent, info = sm.plan(points, params)
        controls.append(dict(gate=gate, unchanged=(path, events) == (samples, sent),
                             status=info["bias_compensation"]["axes"]["000"]))
    bounds = [1300, 1600]
    covered = dict(schema=1, axes={"000": dict(range=bounds, targets=bounds,
                                              bias_pos=[0, 0], bias_neg=[0, 0])})
    try:
        sm.plan(points, replace(cfg, bias_table=covered))
    except ValueError as exc:
        reason = str(exc)
    else:
        reason = None
    return dict(seed=seed, index=2, original=case, minimal=minimal, controls=controls,
                grid=[chord(a, b) for a, b in zip(grid, grid[1:])], blocks=blocks,
                covered_rejection=reason)


def render(data):
    lines = ["# 底座合并块复查", "", "固定种子 20261221，索引 2（从 0 起）。原件和缩减输入见 summary.json。",
             "默认无表，标准档，仅 000 运动。时间以段起点为零，单位 ms，偏差单位 P。", "",
             "|阶段|起止|采样弦偏差|峰值时刻|整数目标|指令插值最大误差|",
             "|---|---|---:|---:|---:|---:|"]
    for stage in ("grid", "blocks"):
        for b in data[stage]:
            err = f"{b['command_error_p']:.4f}" if stage == "blocks" else "—"
            lines.append(f"|{stage}|{b['start_ms']}–{b['end_ms']}|{b['chord_p']:.4f}|"
                         f"{b['peak_ms']:.2f}|{b.get('target_p', '—')}|{err}|")
    lines += ["", "366–652 ms 不足底座 300 ms 下限，合并至 958 ms 后失去中间切点。"
              "另有 958–1335 ms 末块在底座合并前已经超限，网格吸收短尾后未重新切弦。"
              "采样弦取 S 曲线两端浮点值，指令插值另按整数目标每 1 ms 对照 S 曲线。两者均未测机械路径。",
              f"无表通过 check_events。无 000 曲线的对照 {data['controls']}。"
              f"换成覆盖 000 的零偏置表则为 {data['covered_rejection']}。",
              "check_events 校验指令范围、时序、分帧及 001–003 模型路径，不检查弦。"
              "前馈只对实际补偿轴执行合并弦拒绝。调整分块会改变指令，保留默认，另行验证重定时与总线回读。"]
    return "\n".join(lines)+"\n"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path)
    args = ap.parse_args(argv)
    try:
        data = reproduce()
        report = render(data)
        if args.out:
            save(args.out, data, report)
        print(report)
    except (OSError, ValueError) as exc:
        ap.error(str(exc))


if __name__ == "__main__":
    main()
