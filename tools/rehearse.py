"""仅在独立空目录内走通合成计划、入库、批次分析和论文排版。"""
import argparse
import csv
from datetime import datetime, timedelta, timezone
from hashlib import sha256
import json
from pathlib import Path
import sys

from PIL import Image, ImageDraw

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from experiments import plans
from experiments.analysis import e4, e5, e6
from experiments.analysis.common import require
from experiments.contract import MODULES
from experiments.recorder import Recorder, digest, dump
from experiments.validate_run import validate
from jibot.protocol import _checked
from tools import export_paper_assets, measure_e4

ROOT = Path(__file__).resolve().parents[1]
LABEL = "synthetic · 仅离线接口演练，E5 暂缓，不授权运动"
PARAMS = {"E1": {"safe": {"2": [1390, 1400, 1480, 1490]}},
          "E2": {"start_p": 1510, "step_p": 10}, "E3": {}}


def designs(base, commit):
    for exp, params in PARAMS.items():
        path = base/f"synthetic-{exp}.json"
        dump(path, dict(synthetic=True, plan=plans.generate(exp, params, commit)))
        plan = json.loads(path.read_bytes())["plan"]
        plans.verify(plan, commit)
        yield exp, plan["rows"]
    yield "E4", [dict(pose=f"synthetic-{i}", power="synthetic") for i in range(min(e4.POSES))]
    yield "E5", [dict(pair=i, group=g) for i, g in plans.blocks(e5.GROUPS, e5.N)]
    yield "E6", [dict(cell="synthetic", template_id="synthetic")]


def height(run):
    frames = []
    for s in e4.TIMES:
        y = 40+s//5
        image = Image.new("L", (120, 180), 255)
        draw = ImageDraw.Draw(image)
        for x, t in [(10, 160), (10, 60), (80, y)]:
            draw.line((x, t, x+20, t), fill=0)
        name = f"synthetic-{s}.png"
        image.save(run.path/name)
        frames.append(dict(image=name, s=s, zero=[160, .5], upper=[60, .5], tip=[y, .5],
                           firmware_mm=65, cad_mm=80))
        for j in e4.AXES:
            for k in range(3):
                run.event("read", j, 1500+k-1, t_ms=s*1000+j*10+k, sample_s=s)
    path = run.path/"synthetic-marks.json"
    dump(path, dict(synthetic=True, same_plane=True, fixed_view=True, zero_stable=True,
                    clearance_verified=True, span_mm=50, frames=frames))
    return measure_e4.measure(path)


def video(run, group, summary):
    frame = _checked(("$IP"+group+"1234").encode()).decode()
    run.event("packet", None, None, t_ms=0, frame=frame)
    summary.update(start_ack=e5.ACK[group], ipev="@IPE1!", lease_ok=True,
                   no_late_abort=True, estop_verified=True, no_extra_compensation=True)
    samples = [[t, 0 if group == "G" else t] for t in (0, 40, 80, 120)]
    return dict(synthetic=True, source="side_video", synchronized=True, fixed_view=True,
                windows=[dict(start_ms=0, end_ms=120, samples=samples)])


def record(base, exp, i, row, commit):
    key = f"synthetic-{exp}-{i:03d}"
    tags = dict(row, batch="synthetic", condition="synthetic", synthetic=True)
    group = row.get("group")
    if exp in ("E1", "E2"):
        tags["start_p"] = row["required_start_p"]
    if exp == "E3":
        tags["stall_rule"] = "synthetic-v1"
    if exp == "E5":
        # 只读沿用既有测试夹具，不从标定候选生成规则。
        fixture = json.loads((ROOT/"tests/fixtures/synthetic_e5_rule.json").read_bytes())
        require(fixture["synthetic"] is True, "仅可使用合成夹具")
        tags.update(stall_rule=fixture, firmware_sha256=sha256(("synthetic-"+group).encode()).hexdigest())
    nominal = [1500]*6
    nominal[2] = row.get("target_p", 1500)
    points = [[0, nominal]]
    start = datetime(2026, 1, 1, tzinfo=timezone.utc) + timedelta(minutes=i)
    meta = dict(experiment=exp, tags=tags, settings={"synthetic": True}, ipv="@IPV2!",
                dirty=False, commit=commit, started_at=start.isoformat(), recording_sha256=digest(points))
    with Recorder(base/"runs"/exp, key, meta) as run:
        dump(run.path/"recording.json", points)
        summary = dict(synthetic=True, status="ok", estop=False, safety_ok=True)
        vision = None
        if exp == "E4":
            vision = height(run)
        elif exp == "E5":
            vision = video(run, group, summary)
        else:
            target = nominal[2]
            if exp == "E3" and group != "baseline":
                target -= 4
            duration = row.get("duration_ms", 400)
            run.event("target", 2, target, duration, t_ms=0)
            if exp == "E1":
                summary.update(hold_ok=True, limits_ok=True, no_extrapolation=True)
                for k in range(3):
                    run.event("read", 2, target+row["direction"]+k-1, t_ms=800+100*k)
            elif exp == "E2":
                run.event("read", 2, tags["start_p"], t_ms=20)
                run.event("read", 2, target+4, t_ms=120)
                for k in range(3):
                    run.event("read", 2, target, t_ms=duration+50*k)
            elif exp == "E3":
                summary.update(command_p=[*nominal[:2], target, *nominal[3:]], stall_ms=80, calibration_ok=True, no_visual_move=True)
                if group == "preview":
                    vision = dict(synthetic=True, confirmed=True, preview_available=True,
                                  vision_xy_mm=[4, 0], relative_fk_xy_mm=[4, 0])
            else:
                summary.update(dict.fromkeys(e6.CHECKS, True))
                vision = dict(dict.fromkeys(e6.VISION, True), synthetic=True,
                              offset_xy_mm=[3, 4], final_location="synthetic")
        if exp in ("E3", "E5", "E6"):
            summary.update(settled=True, nominal_p=nominal)
            for j in range(6):
                error = 4 if j == 2 and group == "baseline" else 0
                for k in range(3):
                    run.event("read", j, nominal[j]+error+k-1, t_ms=1000+j*10+k, endpoint=True)
        run.finish(summary, vision)
    errors = validate(run.path, exp)
    require(not errors, f"{key} 校验失败 {errors}")
    return key


def export(base, ids):
    tables = {}
    for path in sorted((base/"tables").glob("*.csv")):
        with path.open(encoding="utf8", newline="") as f:
            header, *rows = csv.reader(f)
        index = header.index("run_id")
        require(rows and all(len(row) == len(header) and row[index] in ids for row in rows),
                f"{path.name} 运行编号不可追溯")
        tables[path.stem] = header, rows, path.name
    require(len(tables) == len(MODULES), "分析表缺失")
    dest = base/"paper/tables"
    export_paper_assets.render(tables, dest, True, LABEL)
    for name in tables:
        for ext in ("md", "tex"):
            require("synthetic" in (dest/f"{name}.{ext}").read_text("utf8"), "论文表标记缺失")
    return list(tables)


def rehearse(out):
    base = Path(out).resolve()
    for name in ("experiments", "docs", "firmware", ".git"):
        require(not base.is_relative_to((ROOT/name).resolve()), "拒绝写入正式目录")
    base.mkdir(parents=True, exist_ok=True)
    require(not any(base.iterdir()), "演练目录必须为空")
    commit = plans.head()
    report = dict(synthetic=True, notice=LABEL, commit=commit, plans=[], validated={}, analyses=[],
                  model="固定合成值，三读偏移 −1/0/+1 P，E3 基线终差 4 P，E2 下降时刻 120 ms")
    ids = set()
    for exp, rows in designs(base, commit):
        if exp in PARAMS:
            report["plans"].append(exp)
        for i, row in enumerate(rows):
            ids.add(record(base, exp, i, row, commit))
        report["validated"][exp] = len(rows)
        ok, detail = MODULES[exp].run(base)
        require(ok, detail)
        report["analyses"].append(exp)
    for path in (base/"tables").glob("*.md"):
        path.write_text("# "+LABEL+"\n\n"+path.read_text("utf8"), encoding="utf8")
    report["exports"] = export(base, ids)
    dump(base/"report.json", report)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT/"logs/rehearsal")
    args = parser.parse_args()
    try:
        print(json.dumps(rehearse(args.out), ensure_ascii=False, indent=2))
    except (OSError, ValueError, TypeError, KeyError) as exc:
        parser.error(f"合成演练未完成（{exc}）")
