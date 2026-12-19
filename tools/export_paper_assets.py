"""生成可按 run_id 回查的论文表格，不重算或填补测量。"""
import argparse
import csv
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def inventory(base):
    ids, summaries = set(), []
    for folder in sorted((base / "E0").glob("*/meta.json")):
        run = load(folder)["run_id"]
        original = load(folder.with_name("summary.json"))["original"]
        if run != folder.parent.name or run != "E0-" + str(original["id"]):
            raise ValueError(f"E0 原始 id 不匹配 {folder}")
        ids.add(run)
    runs = base / "runs"
    for folder in sorted(runs.glob("E[1-6]/*")) + sorted(runs.glob("E[1-6]-*")):
        if not folder.is_dir():
            continue
        run = folder.name
        if run in ids:
            raise ValueError(f"重复 run_id {run}")
        meta, summary = folder / "meta.json", folder / "summary.json"
        info = load(meta) if meta.exists() else {}
        exp = folder.parent.name if folder.parent != runs else run.split("-")[0]
        if info and (info["run_id"] != run or info["experiment"] != exp):
            raise ValueError(f"归档名不匹配 {folder}")
        if info.get("tags", {}).get("synthetic"):
            raise ValueError(f"禁止导出合成数据 {run}")
        data = load(summary) if summary.exists() else {}
        ids.add(run)
        summaries.append([run, exp, data.get("status", "缺摘要") if info else "缺元数据",
                          data.get("event_count", ""), data.get("reason", "")])
    return ids, summaries


def md(value):
    return str(value).replace("&", "&amp;").replace("<", "&lt;").replace("|", "&#124;").replace("\n", "<br>")


def tex(value):
    special = {"\\": r"\textbackslash{}", "^": r"\textasciicircum{}", "~": r"\textasciitilde{}"}
    return "".join(special.get(c, "\\" + c if c in "_%$&#{}" else c)
                   for c in str(value).replace("\n", " "))


def export(base, dest, latex=False):
    ids, summaries = inventory(base)
    tables = {}
    for source in sorted((base / "tables").glob("*.csv")):
        # 成本台账与先验分析不属于按 run_id 索引的实验结果。
        if source.name in ("C1_cost.csv", "C2_power.csv", "C3_observability.csv"):
            continue
        with source.open(encoding="utf-8-sig", newline="") as file:
            header, *rows = csv.reader(file)
        index = header.index("run_id")
        for row in rows:
            if len(row) != len(header) or row[index] not in ids:
                raise ValueError(f"{source} 存在无法追溯的行 {row}")
        tables[source.stem] = header, rows, source.name
    if summaries:
        tables["runs"] = ["run_id", "实验", "原始状态", "事件数", "原因"], summaries, "summary.json"
    render(tables, dest, latex)


def render(tables, dest, latex, notice=None):
    dest.mkdir(parents=True, exist_ok=True)
    for name, (header, rows, source) in tables.items():
        historic = rows and all(str(r[header.index("run_id")]).startswith("E0-") for r in rows)
        label = "E0 历史示例 / 基线" if historic else "运行台账（含失败，按分析判据解读）"
        title = f"{notice or label} · {source}"
        body = [header, ["---"] * len(header), *rows]
        lines = ["| " + " | ".join(map(md, r)) + " |" for r in body]
        (dest / (name + ".md")).write_text("# " + title + "\n\n" + "\n".join(lines) + "\n",
                                           encoding="utf8", newline="\n")
        if latex:
            lines = [r"\noindent " + tex(title) + r"\par", r"\begin{longtable}{" + "l"*len(header) + "}"]
            lines.extend(" & ".join(map(tex, r)) + r" \\" for r in [header, *rows])
            lines.append(r"\end{longtable}")
            (dest / (name + ".tex")).write_text("\n".join(lines) + "\n", encoding="utf8", newline="\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--latex", action="store_true", help="同时生成 longtable 片段")
    parser.add_argument("--out", type=Path, default=ROOT / "docs/paper/tables")
    args = parser.parse_args()
    export(ROOT / "experiments", args.out, args.latex)
