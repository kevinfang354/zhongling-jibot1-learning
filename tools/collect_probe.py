"""E1 单轴逐次授权采集。--dry-run 仅列计划，正式采集会运动。"""
import argparse
import json
from pathlib import Path
from statistics import median
import subprocess
import sys
import time

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import hold_guard
from experiments.analysis import e1
from experiments.analysis.common import BASE, require
from experiments.recorder import Recorder, dump
from experiments.validate_run import validate
from jibot import protocol
from jibot.config import ACCEL, RATE
from tools import preflight

WAIT, GAP = e1.WAIT_MS + 30, e1.GAP_MS + 10
LOGS = BASE.parent / "logs"


def plan(args):
    try:
        grid = [int(x) for x in args.grid.split(",")]
    except ValueError:
        raise ValueError("网格须用逗号分隔整数脉冲") from None
    require(0 <= args.axis <= 5, "轴号须为 0–5")
    require(len(grid) in e1.GRID, "网格须有 9–11 点")
    steps = [b-a for a, b in zip(grid, grid[1:])]
    require(min(steps) > 0 and max(steps)-min(steps) <= 1, "网格须递增且等距，步长差不超过 1 P")
    require(500 <= args.low < grid[0] and grid[-1] < args.high <= 2500,
            "脉冲须在 500–2500 P，low、high 须严格位于网格两侧")
    require(200 <= args.duration_ms <= 9999, "单步时长须为 200–9999 ms")
    require(args.axis != 0 or args.duration_ms >= 300, "000 单步时长不得短于 300 ms")
    require(args.batch.strip() and args.condition.strip(), "批号和工况不得为空")
    rows = []
    for sweep in e1.SWEEPS:
        for sign in ((-1, 1) if args.desc_first else (1, -1)):
            entry = args.low if sign == 1 else args.high
            for i, p in enumerate(grid[::sign]):
                rows.append(dict(axis=args.axis, sweep=sweep, direction=sign,
                                 entry_p=None if i else entry, target_p=p))
    return rows


def preview(args, rows):
    print(f"批号 {args.batch} 工况 {args.condition}，start_p 取前次实测中位数")
    for i, row in enumerate(rows, 1):
        if row["entry_p"] is not None:
            print(f"入口 {row['entry_p']} P，按实测位移 10 ms/P，至少 600 ms，超过 9999 ms 拒绝")
        print(f"{i:02} 轴 {args.axis:03} sweep={row['sweep']} direction={row['direction']:+d} "
              f"target_p={row['target_p']} T={args.duration_ms} ms")
    # 首次位置未知，以相对入口的最大许可位移估计。
    travel = min(9999, max(600, (args.high-args.low+40)*10))
    ms = len(rows)*(args.duration_ms+WAIT+2*GAP) + 4*(travel+WAIT+2*GAP)
    print(f"共 {len(rows)} 个停点，按入口最长行程约 {ms/1000:.1f} 秒，另计确认、通信和写盘时间")


def read(link, axis, ipv):
    for attempt in range(3):
        link.reset_input_buffer()
        if axis == 0 and ipv == "@IPV1!":
            return preflight.read_axis(link, axis, ipv)
        frame = protocol.prad(axis)
        require(link.write(frame) == len(frame), "查询短写")
        raw = link.read_until(b"!", 512)
        require(raw.endswith(b"!"), f"{axis:03} 回读超时或截断")
        p = protocol.read_value(axis, raw)
        if p is not None and raw == f"#{axis:03}P{p:04}!".encode():
            require(500 <= p <= 2500, f"{axis:03} 回读越界 {p} P")
            return p
        if attempt < 2:
            time.sleep(.02)
    raise ValueError(f"{axis:03} 三次回包不匹配")


def confirm(label):
    require(input(label + "，输入“确认”继续 ").strip() == "确认", "未逐项确认")


def in_window(args, p):
    require(args.low-40 <= p <= args.high+40, f"轴 {args.axis:03} 回读 {p} P 超出入口保护区")


def move(link, args, report, record, run=None):
    axis, target, duration = args.axis, record["target_p"], record["duration_ms"]
    distance = abs(target-record["start_p"])
    seconds = duration/1000
    require(duration <= 9999 and (axis != 0 or duration >= 300) and
            distance <= min(RATE[axis]*seconds, ACCEL[axis]*seconds**2/2),
            "实测位移与时长不满足 RATE/ACCEL 或底座时长限制")
    ref = report["initial_p"].copy()
    ref[axis] = record["start_p"]
    end = ref.copy()
    end[axis] = target
    hold_guard.require([ref, end])
    confirm(f"空载、机械限位和路径已核实，授权 {axis:03} 从 {ref[axis]} 到 {target} P / {duration} ms")
    frame = protocol.position(axis, target, duration).encode("ascii")
    require(link.write(frame) == len(frame), "运动帧短写")
    if run:
        run.event("target", axis, target, duration)
    deadline = time.monotonic() + seconds + e1.DEADLINE_MS/1000
    time.sleep(seconds + WAIT/1000)
    values, poses = record["reads"], record["hold_samples"]
    for i in range(3):
        if i:
            time.sleep(GAP/1000)
        require(time.monotonic() <= deadline, "超过停稳时限")
        try:
            p = read(link, axis, report["ipv"])
        except (OSError, ValueError) as exc:
            if run:
                run.event("read", axis, None, reason=str(exc))
            raise
        values.append(p)
        if run:
            run.event("read", axis, p)
        in_window(args, p)
        require(max(values)-min(values) <= e1.STABLE_P, "三读极差超过 3 P")
        pose = ref.copy()
        pose[axis] = p
        for other in hold_guard.PITCH:
            if other != axis:
                pose[other] = read(link, other, report["ipv"])
        poses.append(pose)
        require(time.monotonic() <= deadline, "超过停稳时限")
    # 运动轴允许静态偏置，保持门以其停稳中位数、其他轴初姿为参照。
    ref[axis] = median(values)
    metrics = hold_guard.metrics(ref, poses)
    require(not metrics["reason"], "保持检查失败 " + metrics["reason"])
    confirm("本次未急停、未碰限、无接触且保持安全")
    record["bias_p"] = ref[axis]-target
    return ref[axis]


def collect(args, rows, report, *, opener=None, root=None):
    require(args.port and args.port.strip(), "正式采集须指定 --port")
    folder = Path(root) if root else BASE/"runs/E1"
    if opener is not None:
        require(root and not folder.resolve().is_relative_to(BASE), "合成采集须在独立目录")
    require(not folder.exists() or not any(folder.iterdir()), "E1 目录非空，请先人工归档整批")
    require(not subprocess.check_output(["git", "status", "--porcelain"], cwd=BASE),
            "工作树不干净，拒绝采集")
    for item in preflight.CHECKLIST:
        confirm(item)
    link = (opener or preflight.open_link)(args.port)
    settings = report["settings"]
    try:
        ipv = report["ipv"] = preflight.version(link)
        initial = report["initial_p"] = [read(link, j, ipv) for j in range(6)]
        print(f"{ipv} 初始六轴 P {initial}", flush=True)
        start = initial[args.axis]
        in_window(args, start)
        settings.update(initial_p=initial)
        for row in rows:
            tags = dict(batch=args.batch, condition=args.condition, sweep=row["sweep"],
                        direction=row["direction"], start_p=start)
            if opener is not None:
                tags["synthetic"] = True
            entry = row["entry_p"]
            if entry is not None:
                action = dict(start_p=start, target_p=entry, duration_ms=max(600, 10*abs(start-entry)),
                              reads=[], hold_samples=[])
                report["entries"].append(action)
                try:
                    start = move(link, args, report, action)
                except (Exception, KeyboardInterrupt) as exc:
                    failed = Recorder.start_run("E1", ipv, settings, rows, tags, root)
                    failed.finish(dict(status="failed", safety_ok=False, estop=None, entry=action,
                                       reason=f"入口失败 {type(exc).__name__} {exc}"))
                    raise
                tags["start_p"] = start
            run = Recorder.start_run("E1", ipv, settings, rows, tags, root)
            record = dict(run_id=run.path.name, start_p=start, target_p=row["target_p"],
                          duration_ms=args.duration_ms, reads=[], hold_samples=[], status="failed")
            report["runs"].append(record)
            try:
                meta = json.loads((run.path/"meta.json").read_bytes())
                require(not meta["dirty"] and meta["commit"] == report.setdefault("commit", meta["commit"]),
                        "工作树或提交已变化")
                require((row["target_p"]-start)*row["direction"] > 0, "实测起点与扫向不符")
                start = move(link, args, report, record, run)
                run.finish(dict(status="ok", estop=False, safety_ok=True, hold_ok=True, limits_ok=True,
                                no_extrapolation=True, hold_samples=record["hold_samples"]))
                errors = validate(run.path, "E1")
                require(not errors, "合同失败 " + "、".join(errors))
            except (Exception, KeyboardInterrupt) as exc:
                failure = dict(status="failed", safety_ok=False, estop=None,
                               reason=f"{type(exc).__name__} {exc}", hold_samples=record["hold_samples"])
                if run.closed:
                    # 仅本次新建的候选摘要，保留被拒原件，禁止被分析误收。
                    (run.path/"summary.json").rename(run.path/"rejected_summary.json")
                    dump(run.path/"summary.json", dict(failure, event_count=run.seq))
                else:
                    run.finish(failure)
                raise
            record["status"] = "ok"
            print(f"{run.path.name} 目标 {row['target_p']} 三读 {record['reads']} 偏置 {record['bias_p']:+} P")
    finally:
        link.close()


class Parser(argparse.ArgumentParser):
    def error(self, message):
        self.exit(2, f"参数缺失或无效，请核对必填项、整数和选项（{message}）\n")


def main(argv=None):
    parser = Parser(description=__doc__, allow_abbrev=False)
    for name in ("axis", "low", "high", "duration-ms"):
        parser.add_argument("--"+name, type=int, required=True)
    parser.add_argument("--grid", required=True, help="逗号分隔，递增等距 9–11 点")
    for name in ("batch", "condition"):
        parser.add_argument("--"+name, required=True)
    parser.add_argument("--port")
    parser.add_argument("--report", type=Path, help="logs/ 下新建的 JSON 文件")
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--desc-first", action="store_true", help="每遍先下行后上行")
    args = parser.parse_args(argv)
    try:
        rows = plan(args)
        preview(args, rows)
        if args.dry_run:
            return 0
        settings = {k: v for k, v in vars(args).items() if k not in ("report", "dry_run")}
        report = dict(settings=dict(settings, entry_ms_per_p=10, entry_min_ms=600, entry_max_ms=9999,
                                    wait_ms=WAIT, gap_ms=GAP), entries=[], runs=[])
        if args.report:
            require(LOGS.resolve() in args.report.resolve().parents and args.report.suffix == ".json",
                    "报告只允许 logs/ 下新 JSON 文件")
            args.report.parent.mkdir(parents=True, exist_ok=True)
            with args.report.open("x", encoding="utf8") as output:
                try:
                    collect(args, rows, report)
                except (Exception, KeyboardInterrupt) as exc:
                    report["failure"] = f"{type(exc).__name__} {exc}"
                    raise
                finally:
                    json.dump(report, output, indent=2, ensure_ascii=False)
        else:
            collect(args, rows, report)
        print("全部停点合同通过，仍须单独审核整批判据")
        return 0
    except (ValueError, OSError, EOFError, KeyboardInterrupt, subprocess.SubprocessError) as exc:
        print(f"停止采集（{type(exc).__name__} {exc}），不补发、不回位，现场按规程处置")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
