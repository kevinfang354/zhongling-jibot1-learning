"""隔离演练 E4 只读链路及拒绝路径。仅使用内存中的合成应答。"""
import argparse
from collections import Counter
from contextlib import redirect_stdout
import csv
import io
import json
from pathlib import Path
import shutil
import sys
from unittest.mock import patch
from xml.etree import ElementTree

from PIL import Image, ImageDraw

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from experiments.analysis import e4
from experiments.analysis.common import BASE, require
from experiments.recorder import dump
from experiments.validate_run import validate
from tools import backup_runs, collect_e4, e4_finalize, export_paper_assets, preflight

ROOT = BASE.parent
LABEL = "synthetic · E4 离线接口演练，不授权运动"
QUERIES = {b"$IPV!", b"$BUS:000!", *(f"#{j:03d}PRAD!".encode() for j in range(6))}


class Link:
    def __init__(self, i=0, fault=""):
        self.i, self.fault = i, fault
        self.ns, self.sent, self.closed = 0, [], False

    def monotonic_ns(self):
        return self.ns

    def sleep(self, seconds):
        self.ns += round(seconds * 1e9)

    def write(self, frame):
        require(not self.closed and frame in QUERIES & preflight.ALLOWED, "非只读查询或已关闭")
        self.sent.append(bytes(frame))
        return len(frame)

    def read_until(self, *args):
        self.ns += 100_000_000 if self.fault == "错过" else 1_000_000
        n, frame = len(self.sent), self.sent[-1]
        if n == 1:
            return {"无回包": b"", "错版本": b"@IPV3!", "IPV1": b"@IPV1!"}.get(self.fault, b"@IPV2!")
        if self.fault == "超时" and n == 2:
            return b""
        if self.fault == "极差" and n == 6:
            return b"#001P1506!"
        if frame == preflight.BUS:
            return b"@BUS:000:TX=1:RX=12:ERR=00:MS=5:HEX="+b"@000P-P1500!".hex().encode()+b"!"
        return frame[:4]+f"P{1500 + (10*self.i if frame[3:4] == b'2' else 0)}!".encode()

    def close(self):
        self.closed = True


def capture(base, link, batch="synthetic", commit="a"*40):
    answers = ["确认"]*4 + ["是" if link.fault == "急停" else "否",
                            "否" if link.fault == "安全失败" else "是"]
    with patch("builtins.input", side_effect=answers), redirect_stdout(io.StringIO()), \
            patch("subprocess.check_output", side_effect=[commit, ""]), \
            patch.object(collect_e4, "time", link), \
            patch("experiments.binding.monotonic_ns", link.monotonic_ns), \
            patch("experiments.recorder.monotonic_ns", link.monotonic_ns):
        folder, ok = collect_e4.collect("synthetic", f"P{link.i}", "synthetic", batch, "test",
                                        opener=lambda _: link, root=base/"runs/E4")
    require(link.closed and not (folder/"commands.jsonl").read_bytes(), "关闭或静态采集异常")
    return folder, ok


def pictures(folder):
    frames = []
    for k, s in enumerate(e4.TIMES):
        name = f"synthetic-{s}.png"
        im = Image.new("RGB", (320, 240), "white")
        draw = ImageDraw.Draw(im)
        draw.text((10, 4), f"synthetic   {s} s", fill="black")
        draw.line((40, 30, 40, 210), fill="black")
        for y in range(30, 211, 10):
            draw.line((30, y, 50, y), fill="black")
        draw.line((150, 110+k, 220, 110+k), fill="red")
        with (folder/name).open("xb") as f:
            im.save(f, "PNG")
        frames.append(dict(s=s, image=name, zero=[210, 1], upper=[30, 1], tip=[110+k, 1]))
    return frames


def annotate(folder):
    path = folder/"E4_marks.json"
    dump(path, dict(synthetic=True, same_plane=True, fixed_view=True, zero_stable=True,
                    clearance_verified=True, span_mm=90, frames=pictures(folder)))
    return path


def reject(error, reason, call, *args, **kwargs):
    try:
        call(*args, **kwargs)
    except error as exc:
        require(reason in str(exc), f"拒绝原因不符 {exc}")
        return
    raise ValueError(f"未拒绝 {reason}")


def snapshot(base):
    return {p: backup_runs.digest(p) for p in base.rglob("*") if p.is_file()}


def rehearse(out):
    out = Path(out).resolve()
    require(not any(out.is_relative_to((ROOT/p).resolve()) for p in ("experiments", "docs", "firmware", ".git")),
            "禁止写入正式目录")
    out.mkdir(parents=True, exist_ok=True)
    require(not any(out.iterdir()), "演练目录须为空")
    report = dict(synthetic=True, notice=LABEL, steps=[], queries={})
    steps, queries = report["steps"], report["queries"]
    base = out/"synthetic"

    def collect(path, i, fault="", **options):
        link = Link(i, fault)
        key = f"{path.name}/P{i}"
        try:
            folder, ok = capture(path, link, **options)
        finally:
            queries[key] = [frame.decode("ascii") for frame in link.sent]
        if ok:
            zero = b"$BUS:000!" if fault == "IPV1" else b"#000PRAD!"
            expected = [f"#{j:03d}PRAD!".encode() if j else zero for j in collect_e4.ORDER]
            require(link.sent == [b"$IPV!"]+expected*5, "轴序或版本查询不符")
            require(validate(folder) == ["缺文件 vision.json"], "采集待组装状态异常")
        return folder, ok

    def check(name, fn, *args):
        try:
            fn(*args)
            steps.append(dict(name=name, passed=True))
        except Exception as exc:
            steps.append(dict(name=name, passed=False, error=f"{type(exc).__name__} {exc}"))

    runs = []

    def success():
        for i in range(6):
            folder, ok = collect(base, i)
            require(ok, "采集失败")
            runs.append(folder)
            e4_finalize.finalize(folder, annotate(folder), analyze=i == 5)
            require(not validate(folder), "完整合同失败")
        with (base/"tables/E4_height.csv").open(encoding="utf8", newline="") as stream:
            header, *rows = csv.reader(stream)
        ids = Counter(row[header.index("run_id")] for row in rows)
        require(ids == {p.name: 5 for p in runs}, "表格来源不符")
        require("达到预注册判据" in (base/"tables/E4_height.md").read_text("utf8"), "批次失败")
        svg = ElementTree.parse(base/"figures/E4_height.svg")
        require(len(svg.findall(".//{*}polyline")) == 6, "曲线数不符")
        export_paper_assets.render({"E4_height": (header, rows, "E4_height.csv")}, base/"paper", False, LABEL)
        require("synthetic" in (base/"paper/E4_height.md").read_text("utf8"), "缺合成标记")

    def backup():
        target = backup_runs.backup(base/"runs", out, "archive")
        manifest = e4_finalize.read_json(target/"manifest.json")
        require(manifest["files"] == {p.relative_to(base/"runs").as_posix(): v
                                      for p, v in snapshot(base/"runs").items()}, "清单不符")
        before = snapshot(target)
        reject(FileExistsError, "已存在", backup_runs.backup, base/"runs", out, "archive")
        require(snapshot(target) == before, "副本改变")

    def failure(fault, reason, count):
        path = out/fault
        folder, ok = collect(path, 0, fault)
        summary = e4_finalize.read_json(folder/"summary.json")
        require(not ok and summary["status"] == "failed" and reason in summary["reason"], "失败原因不符")
        require(e4_finalize.read_json(folder/"vision.json") is None and validate(folder), "失败未留档")
        rows = (folder/"trace.jsonl").read_text("utf8").splitlines()
        require(len(rows) == count and len(queries[f"{fault}/P0"]) == count+1, "异常后继续查询")
        if not count:
            require(e4_finalize.read_json(folder/"meta.json")["ipv"] is None, "启动失败仍记版本")
        if fault == "超时":
            require(json.loads(rows[0])["p"] is None, "未保留 null")
        if fault in ("急停", "安全失败"):
            require((summary["estop"], summary["safety_ok"]) == (fault == "急停", fault == "急停"),
                    "人工回答未保存")
        before = snapshot(folder)
        reject(ValueError, "summary", e4_finalize.finalize, folder, folder/"E4_marks.json")
        require(not e4.run(path)[0] and before == snapshot(folder), "失败被采纳或原件改变")

    def version():
        folder, ok = collect(out/"IPV1", 0, "IPV1")
        require(ok, "IPV1 未通过")
        e4_finalize.finalize(folder, annotate(folder))

    def batch(name, count, reason, **options):
        path = out/name
        for src in runs[:count-1]:
            shutil.copytree(src, path/"runs/E4"/src.name)
        for i in range(6, count-1):
            extra, ok = collect(path, i)
            require(ok, "额外姿态失败")
            e4_finalize.finalize(extra, annotate(extra))
        folder, ok = collect(path, count-1, **options)
        require(ok, "末姿态失败")
        marks = annotate(folder)
        before = snapshot(path)
        reject(ValueError, reason, e4_finalize.finalize, folder, marks, analyze=True,
               out=BASE if name == "正式目录" else None)
        require(before == snapshot(path), "拒绝后仍落盘")

    def existing():
        folder = runs[0]
        before = snapshot(folder)
        reject(FileExistsError, "已存在", e4_finalize.finalize, folder, folder/"E4_marks.json")
        require(before == snapshot(folder), "原件改变")

    check("六姿态采集、标注、双模型、分析与论文表", success)
    check("清单复核与重复备份", backup)
    for fault, reason, n in [("超时", "回读失败", 1), ("极差", "极差", 5), ("错过", "错过", 12),
                             ("无回包", "IPV", 0), ("错版本", "IPV", 0),
                             ("急停", "安全确认", 60), ("安全失败", "安全确认", 60)]:
        check(fault, failure, fault, reason, n)
    check("IPV1", version)
    check("已有视觉文件", existing)
    for name, count, reason, options in [
            ("五姿态", 5, "完整", {}), ("十姿态", 10, "完整", {}),
            ("混批", 6, "混用", {"batch": "other"}), ("混提交", 6, "混用", {"commit": "b"*40}),
            ("正式目录", 6, "合成数据禁止", {})]:
        check(name, lambda: batch(name, count, reason, **options))
    counts = Counter(frame for frames in queries.values() for frame in frames)
    report.update(passed=all(s["passed"] for s in steps), count=counts.total(), types=dict(counts))
    dump(out/"report.json", report)
    with (out/"report.md").open("x", encoding="utf8") as stream:
        print("#", LABEL, "\n", file=stream)
        for step in steps:
            print("-", step["name"], "通过" if step["passed"] else "失败 "+step["error"], file=stream)
        print(f"\n合计 {counts.total()} 帧\n", file=stream)
        for frame, count in counts.items():
            print("-", frame, count, file=stream)
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT/"logs/rehearsal_e4")
    args = parser.parse_args(argv)
    try:
        result = rehearse(args.out)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    print(args.out/"report.md")
    return int(not result["passed"])


if __name__ == "__main__":
    raise SystemExit(main())
