"""从一次冻结的跨格台账重建 C1，失败格留在分母。"""
import argparse
import csv
from datetime import date, datetime
from decimal import Decimal
from pathlib import Path
import re

from .common import BASE, require, number
from ..contract import text
from ..validate_run import loads

GROUPS = ("transfer", "reteach")
PHASES = ("teach", "reteach", "review", "locate", "verify", "failure")
PARTS = ("arm_board", "power", "host", "usb_camera", "mount", "board", "side_rig", "ruler")
HEADER = ("来源", "指标", "对象", "数值", "单位", "条目id")


def duration(row):
    a, b = (datetime.fromisoformat(row[k]) for k in ("start", "end"))
    require(a.tzinfo and b.tzinfo and a <= b, f"{row['id']} 起止时间无效")
    return a, b, (b-a).total_seconds()/60


def minutes(value):
    require(number(value) >= 0, "分钟数不能为负")
    return value


def analyze(data):
    plan, attempts, calibration, bom = (data[k] for k in ("plan", "attempts", "calibration", "bom"))
    require(type(data["synthetic"]) is bool, "须标记数据来源")
    label = "synthetic" if data["synthetic"] else "台账"
    result = []
    require(all(isinstance(group, list) for group in (attempts, calibration, bom)), "明细应为数组")
    if not attempts and not calibration and not bom:
        return result
    entries = [plan, *attempts, *calibration, *bom]
    ids = [e["id"] for e in entries]
    require(all(text(i) and re.fullmatch(r"[\w.-]+", i) for i in ids) and len(ids) == len(set(ids)),
            "条目 id 缺失或重复")

    def emit(metric, subject, value, unit, sources):
        refs = [plan["id"], *(r["id"] for r in sources)]
        result.append([label, metric, subject, value, unit, ",".join(refs)])

    cells = plan["cells"]
    require(isinstance(cells, list) and cells and all(text(x) for x in cells)
            and type(plan["cell_count"]) is int and len(cells) == len(set(cells)) == plan["cell_count"], "预登记格集无效")
    require(all(text(plan[k]) for k in ("operator", "block", "placement", "demo_start", "demo_end"))
            and type(plan["budget"]) is int and plan["budget"] == 1, "方案条件缺失或预算错误")
    expected = [(cell, group) for i, cell in enumerate(cells) for group in GROUPS[::1 if i%2 == 0 else -1]]
    require([(r["cell"], r["group"]) for r in attempts] == expected, "缺格、重复、未配对或未交错")
    require(len({r["run_id"] for r in attempts}) == len(attempts), "run_id 重复")
    previous = None
    templates = {}
    labor = dict.fromkeys(GROUPS, 0)
    for r in attempts:
        a, b, wall = duration(r)
        require(previous is None or a >= previous, "尝试顺序或起止时间错误")
        previous = b
        require(text(r["run_id"]) and type(r["passed"]) is bool and
                (r["passed"] or text(r["failure_stage"])), "缺运行编号、验收或失败阶段")
        people = r["people"]
        require(type(people) is int and people > 0, "人员数无效")
        active = sum(minutes(r[k]) for k in PHASES)
        require(abs(active+minutes(r["wait"])-wall) < 1e-6, "工时与起止不符")
        labor[r["group"]] += people*active
        template = r["template_id"]
        require(text(template), "缺模板")
        if r["group"] == "reteach" or r["teach"] or r["reteach"] or not templates:
            require(template not in templates, "重教必须使用新模板")
            templates[template] = r["group"]
        else:
            require(templates.get(template) == "transfer", "未登记的模板")

    for group in GROUPS:
        rows = [r for r in attempts if r["group"] == group]
        emit("人工", group, labor[group], "人分", rows)
        emit("设备等待", group, sum(r["wait"] for r in rows), "分钟", rows)
        emit("通过格数", group, sum(r["passed"] for r in rows), "格", rows)
        for r in rows:
            emit("验收", group+"/"+r["cell"], "通过" if r["passed"] else "失败/"+r["failure_stage"],
                 r["run_id"], [r])
    for template, group in templates.items():
        rows = [r for r in attempts if r["template_id"] == template]
        n = sum(r["passed"] for r in rows)
        emit("单模板覆盖", group+"/"+template, f"{n}/{len(cells)}", "格/预登记格", rows)
        emit("尝试", group+"/"+template, len(rows), "次", rows)
    base = labor["reteach"]
    emit("教学节省", "两组", (base-labor["transfer"])/base if base else "不估", "比例", attempts)

    for r in calibration:
        _, _, wall = duration(r)
        require(text(r["version"]) and text(r["change"]) and text(r["verification"])
                and type(r["recalibrations"]) is int and r["recalibrations"] >= 0
                and minutes(r["failed_min"]) <= wall, "缺标定或复核证据")
        for metric, value, unit in (("墙钟", wall, "分钟"), ("人工", minutes(r["person_min"]), "人分"),
                                    ("重标", r["recalibrations"], "次"), ("失败", r["failed_min"], "分钟"),
                                    ("逐轴探针", minutes(r["probe_min"]), "分钟")):
            emit(metric, "标定/"+r["version"], value, unit, [r])

    if bom:
        require({r["part"] for r in bom} == set(PARTS), "BOM 类别不全")
    totals = {}
    for r in bom:
        kind, currency = r["ownership"], r["currency"]
        require(kind in ("existing", "new") and re.fullmatch("[A-Z]{3}", currency)
                and type(r["qty"]) is int and r["qty"] > 0 and text(r["model"]), "BOM 字段无效")
        date.fromisoformat(r["date"])
        amount = "unknown"
        if r.get("receipt") not in (None, "", "unknown"):
            require(text(r["receipt"]) and number(r["unit_price"]) > 0, "票据或金额无效")
            amount = Decimal(str(r["unit_price"]))*r["qty"]
        part = r["part"]
        bucket = "验证工装" if part in PARTS[-2:] else "执行设备"
        emit("BOM", kind+"/"+part, amount, currency, [r])
        totals.setdefault((kind, bucket, currency), []).append((amount, r))
    for (kind, bucket, currency), items in totals.items():
        amounts, rows = zip(*items)
        emit("BOM 小计", kind+"/"+bucket, "unknown" if "unknown" in amounts else sum(amounts),
             currency, rows)
    for key in ("no_dedicated_gpu", "no_torque_sensor"):
        emit("环境核验", key, "已核实" if plan.get(key) is True and text(plan.get("audit")) else "待核实",
             "", [])
    return result


def run(source, dest=BASE/"tables"):
    source, dest = Path(source), Path(dest)
    data = loads(source.read_text("utf-8-sig"))
    rows = analyze(data)
    if data["synthetic"] and dest.resolve() == (BASE/"tables").resolve():
        raise ValueError("合成台账须使用独立输出目录")
    paths = [dest/("C1_cost."+ext) for ext in ("csv", "md")]
    require(all(path.resolve() != source.resolve() for path in paths), "不能覆盖输入")
    dest.mkdir(parents=True, exist_ok=True)
    with paths[0].open("w", encoding="utf8", newline="") as f:
        csv.writer(f, lineterminator="\n").writerows([HEADER, *rows])
    lines = ["# 跨格成本对照", ""]
    if not rows:
        lines.append("无数据，不估计覆盖或节省。")
    else:
        for row in (HEADER, ["---"]*len(HEADER), *rows):
            lines.append("| " + " | ".join(str(x).replace("|", "&#124;").replace("\n", " ") for x in row) + " |")
    paths[1].write_text("\n".join(lines)+"\n", encoding="utf8", newline="\n")
    return rows


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="只读跨格成本台账，生成 C1 表")
    parser.add_argument("ledger", type=Path)
    parser.add_argument("--out", type=Path, default=BASE/"tables")
    args = parser.parse_args()
    try:
        run(args.ledger, args.out)
    except (OSError, ValueError, KeyError, TypeError, OverflowError) as exc:
        parser.error(f"台账校验失败（{exc}）")
