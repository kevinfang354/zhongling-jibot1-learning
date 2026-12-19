"""单次授权的 E4 静态只读采集，侧视帧由现场独立记录。"""
import argparse
from datetime import datetime, timezone
from pathlib import Path
import sys
import time

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from experiments.analysis.common import BASE, require
from experiments.analysis.e4 import TIMES, AXES, SPAN_P
from experiments.binding import record_run
from experiments.contract import text
from experiments.recorder import Recorder
from tools import preflight

# 三轮交错读取，同轴从上次回包计时。辅助轴各读一次。
ORDER = (*AXES, 0, *AXES, 4, *AXES, 5)
NS = 1_000_000_000


def wait_until(deadline):
    while (remaining := deadline - time.monotonic_ns()) > 0:
        time.sleep(remaining / NS)


def sample(link, ipv, tap, marks):
    start = time.monotonic_ns()
    last = {}
    for s in TIMES:
        deadline = start + s*NS
        if s:
            require(time.monotonic_ns() <= deadline, f"错过 {s} s 采样，禁止补采")
            wait_until(deadline)
        now = time.monotonic_ns()
        utc = datetime.now(timezone.utc).isoformat(timespec="milliseconds")
        marks.append(dict(s=s, utc=utc, monotonic_ns=now, elapsed_s=(now-start)/NS))
        print(f"{s} s  UTC {utc}  单调时钟 {now} ns", flush=True)
        groups = {axis: [] for axis in AXES}
        for axis in ORDER:
            if axis in last:
                wait_until(last[axis] + 100_000_000)
            try:
                p = preflight.read_axis(link, axis, ipv)
            except (OSError, ValueError) as exc:
                reason = f"{s} s 轴 {axis:03d} 回读失败 · {exc}"
                tap.read(axis, None, sample_s=s, reason=reason)
                raise ValueError(reason) from exc
            last[axis] = time.monotonic_ns()
            tap.read(axis, p, sample_s=s)
            if axis in groups:
                values = groups[axis]
                values.append(p)
                require(max(values)-min(values) <= SPAN_P, f"{s} s 轴 {axis:03d} 极差超过 {SPAN_P} P")
            require(tap.error is None, f"记录失败 · {tap.error}")


def answer(question):
    try:
        return {"是": True, "否": False}.get(input(question+"（是/否，其他为未知） ").strip())
    except EOFError:
        return None


def collect(port, pose, power, batch, condition, *, opener=None, root=None):
    tags = dict(pose=pose, power=power, batch=batch, condition=condition)
    require(all(map(text, [port, *tags.values()])), "端口、姿态、供电、批号、工况号均须非空")
    if opener is not None:
        require(root is not None and not Path(root).resolve().is_relative_to(BASE), "假链路须独立目录")
        tags["synthetic"] = True
    for item in preflight.CHECKLIST:
        require(input(f"{item}？逐项输入“确认”继续 ").strip() == "确认", "人工清单未逐项确认")
    settings = dict(port=port, baudrate=115200, read_interval_ms=100, span_p=SPAN_P)
    plan = [dict(sample_s=s, axes=list(ORDER)) for s in TIMES]
    link = None
    try:
        try:
            link = (opener or preflight.open_link)(port)
            ipv = preflight.version(link)
        except (OSError, ValueError) as exc:
            reason = f"连接或 IPV 核对失败 · {exc}"
            folder = Recorder.failed_start("E4", settings, plan, tags, reason, root)
            print(f"{reason}，已留档 {folder}")
            return folder, False
        with record_run("E4", ipv, settings, plan, tags, root) as tap:
            folder = tap.run.path
            print(f"{ipv}  {folder}，侧视请对齐 {TIMES} 秒，立即开始", flush=True)
            marks, reason = [], ""
            try:
                sample(link, ipv, tap, marks)
            except (ValueError, OSError) as exc:
                reason = f"采样 · {exc}"
                print(f"{reason}，立即停查并按规程断动力、承托。", flush=True)
            finally:
                device, link = link, None
                device.close()
            estop = answer("本次是否发生急停？")
            safe = answer("本次全程安全检查是否通过？")
            errors = tap.finish(ok=not reason, reason=reason, estop=estop, safety_ok=safe,
                                defer_vision=True, sample_marks=marks)
            # 完整合同仍须在唯一的 vision.json 落盘后复核。
            ok = errors == ["缺文件 vision.json"] and not reason and estop is False and safe is True
            print("采集完成，待侧视组装及校验" if ok else "未采纳，请保留原件并停查")
            return folder, ok
    finally:
        if link is not None:
            link.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    for key in ("port", "pose", "power", "batch", "condition"):
        parser.add_argument("--"+key, required=True)
    args = parser.parse_args(argv)
    try:
        return int(not collect(**vars(args))[1])
    except (OSError, ValueError, EOFError, KeyboardInterrupt) as exc:
        print(f"采集中止（{type(exc).__name__} {exc}），不得自动重试")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
