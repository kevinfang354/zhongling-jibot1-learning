"""从 E4 只读记录与独立侧视标注独占组装，按完整批次出表。"""
import argparse
from hashlib import sha256
from pathlib import Path
from statistics import median
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from experiments import contract, validate_run
from experiments.analysis import e4
from experiments.analysis.common import BASE, flags, require
from experiments.recorder import dump
from tools import e4_fk, measure_e4


def read_json(path):
    return validate_run.loads(path.read_text("utf-8-sig"))


def samples(reads):
    groups = {(s, j): [] for s in e4.TIMES for j in range(6)}
    for row in reads:
        key = row["sample_s"], row["axis"]
        require(key in groups and contract.pulse(row["p"]), "读数时点、轴或 P 无效")
        groups[key].append(row)
    result = []
    for s in e4.TIMES:
        pulses = []
        for j in range(6):
            rows = groups[s, j]
            require(len(rows) == (3 if j in e4.AXES else 1), f"{s} s 轴 {j:03d} 读数数量不符")
            require(all(b["t_ms"]-a["t_ms"] >= 100 for a, b in zip(rows, rows[1:])),
                    f"{s} s 轴 {j:03d} 读间不足 100 ms")
            pulses.append(median([r["p"] for r in rows]))
        result.append(pulses)
    return result


def batch_check(base, folder, meta, out):
    runs = base/"runs"
    folders = sorted(p for p in [*(runs/"E4").glob("*"), *runs.glob("E4-*")] if p.is_dir())
    require(folder in folders and len(folders) in e4.POSES, "须有完整 6–9 个姿态再出表")
    require(len({p.name for p in folders}) == len(folders), "重复 run_id")
    poses = set()
    synthetic = meta["tags"].get("synthetic", False)
    require(not synthetic or not out.is_relative_to(BASE), "合成数据禁止输出到正式目录")
    for dest in (out, out/"tables", out/"figures"):
        require(not dest.resolve().is_relative_to(runs.resolve()), "输出不能位于原始运行目录内")
    for path in folders:
        if path != folder:
            errors = validate_run.validate(path, "E4")
            require(not errors, f"{path.name} 未通过 · " + " / ".join(errors))
        other = read_json(path/"meta.json")
        tags = other["tags"]
        require(other["commit"] == meta["commit"] and tags["batch"] == meta["tags"]["batch"]
                and tags.get("synthetic", False) == synthetic, "提交、批次或合成标志混用")
        poses.add(tags["pose"])
    require(len(poses) == len(folders), "姿态重复")


def finalize(folder, marks, *, calibration=e4_fk.CALIBRATION_FILE, fk=None, analyze=False, out=None):
    folder, marks = Path(folder).resolve(), Path(marks).resolve()
    summary = read_json(folder/"summary.json")
    require(summary.get("status") == "ok" and summary.get("estop") is False
            and summary.get("safety_ok") is True, "summary 未通过，禁止组装")
    target = folder/"vision.json"
    if target.exists() or target.is_symlink():
        raise FileExistsError("vision.json 已存在，禁止覆盖")
    require(marks.parent == folder, "标注须在本次运行目录内")
    meta = read_json(folder/"meta.json")
    require(meta["experiment"] == "E4" and meta["run_id"] == folder.name, "非本次 E4 记录")
    raw = marks.read_bytes()
    data = validate_run.loads(raw.decode("utf-8-sig"))
    flags(data, *measure_e4.CHECKS)
    require(data.get("synthetic", False) is meta["tags"].get("synthetic", False), "合成标志不一致")
    files = {"meta.json": meta, "summary.json": summary, "recording.json": read_json(folder/"recording.json")}
    for name in ("commands.jsonl", "trace.jsonl"):
        files[name] = [validate_run.loads(line) for line in (folder/name).read_text("utf8").splitlines()]
    require(not files["commands.jsonl"], "静态采集含非只读事件")
    models = e4_fk.heights(samples(files["trace.jsonl"]), calibration)
    if fk is not None:
        # 只接收本次读数、同一标定下可复算的导出，避免错配别次姿态。
        require(read_json(Path(fk)) == models, "FK 文件与本次回读或标定不符")
    vision = measure_e4.from_marks(data, folder, models["frames"])
    vision.update(marks_sha256=sha256(raw).hexdigest(), fk=models)
    files["vision.json"] = vision
    errors = contract.check(folder, files, "E4")
    require(not errors, "组装前检查失败 · " + " / ".join(errors))
    report = analyze or out is not None
    if report:
        require(folder.parent.name == "E4" and folder.parent.parent.name == "runs",
                "出表须按 <基目录>/runs/E4/<run_id> 组织")
        base = folder.parents[2]
        dest = base if out is None else Path(out).resolve()
        batch_check(base, folder, meta, dest)
    dump(target, vision)
    errors = validate_run.validate(folder, "E4")
    require(not errors, "写后校验失败，保留原件 · " + " / ".join(errors))
    if report:
        ok, detail = e4.run(base, out=dest)
        require(ok, detail)
        return detail
    return f"{folder.name} 单次 E4 合同通过，尚未判定批次"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("marks", type=Path)
    parser.add_argument("--calibration", type=Path, default=e4_fk.CALIBRATION_FILE)
    parser.add_argument("--fk", type=Path, help="可选的 e4_fk 多帧结果，须与重算一致")
    parser.add_argument("--analyze", action="store_true", help="最后一个姿态组装时复核全批并出表")
    parser.add_argument("--out", type=Path, help="指定派生表图基目录，同时启用批次复核")
    args = parser.parse_args(argv)
    try:
        print(finalize(args.run, args.marks, calibration=args.calibration, fk=args.fk,
                       analyze=args.analyze, out=args.out))
    except (OSError, ValueError, TypeError, KeyError, AttributeError, IndexError, OverflowError) as exc:
        print(f"E4 组装或复核失败（{exc}），保留原件")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
