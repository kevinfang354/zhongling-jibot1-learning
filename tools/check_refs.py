"""检查离线文献索引和正文引用，不查询或补写出版元数据。"""
import argparse
from collections import Counter
from pathlib import Path
import re

PAPER = Path(__file__).resolve().parents[1]/"docs/paper"
CHECKLIST = "reference_checklist.md"
TASKS = "题名、作者、出处、年份、DOI/arXiv、来源 URL"
ENTRY = re.compile(r"^\s*(\d+)[.、]\s*(.+)$", re.M)
CITE = re.compile(r"(?<!!)\[\s*(\d+(?:\s*[,，–—-]\s*\d+)*)\s*\](?!\()")
ARXIV = re.compile(r"arXiv\s*[:：]\s*\d{4}\.\d{4,5}(?:v\d+)?\b", re.I)
JOURNAL = re.compile(r"IEEE\b|Automatica\b|SIAM\b|\bJournal\b|\bTransactions\b|期刊|学报", re.I)


def parse(text):
    entries, errors = [], []
    global_mark = re.search(r"(?:以下各条|所有条目|全部文献)均?待人工核验", ENTRY.split(text, 1)[0])
    for no, body in ENTRY.findall(text):
        title, _, venue = body.partition("。")[0].partition("，")
        venue = venue.replace("（待人工核验）", "").strip()
        identifier = ARXIV.search(body)
        if identifier:
            venue = identifier[0]
        elif not JOURNAL.search(venue):
            errors.append(f"{no} 缺 arXiv 或期刊标识符")
            venue = ""
        if not global_mark and "待人工核验" not in body:
            errors.append(f"{no} 缺待人工核验标记")
        entries.append((int(no), title.strip(), venue))
    numbers = [i for i, _, _ in entries]
    if not numbers or numbers != list(range(1, len(numbers)+1)):
        errors.append("编号须从 1 连续递增")
    for no, count in Counter(numbers).items():
        if count > 1:
            errors.append(f"编号 {no} 重复")
    return entries, errors


def audit(index, documents):
    entries, errors = parse(index)
    known = {i for i, _, _ in entries}
    used = set()
    for path, text in documents.items():
        for group in CITE.findall(text):
            for part in re.split("[,，]", group):
                bounds = list(map(int, re.split("[–—-]", part)))
                a, b = bounds[0], bounds[-1]
                if b < a:
                    errors.append(f"{path} 引用区间倒序 [{part}]")
                    continue
                cited = {i for i in known if a <= i <= b}
                if len(cited) != b-a+1:
                    errors.append(f"{path} 引用含不存在的编号 [{part.strip()}]")
                used.update(cited)
    return entries, errors, sorted(known-used)


def previous(text):
    result = {}
    for line in text.splitlines():
        if re.match(r"^\|\s*\d+", line):
            cells = [cell.strip() for cell in line.strip("|").split("|")]
            if len(cells) != 7:
                raise ValueError("已有清单列数变化，请保留人工记录后再生成")
            if cells[3:] != [TASKS, "", "", "待核验"]:
                result[tuple(cells[:3])] = cells[3:]
    return result


def run(paper=PAPER):
    index = (paper/"related_work.md").read_text("utf8")
    docs = {p.name: p.read_text("utf8") for p in sorted(paper.glob("*.md")) if p.name != CHECKLIST}
    entries, errors, unused = audit(index, docs)
    path = paper/CHECKLIST
    saved = previous(path.read_text("utf8")) if path.exists() else {}
    lines = ["# 文献核验清单", "",
             "由 `python tools/check_refs.py` 根据[文献索引](related_work.md)生成。"
             "索引的全局待人工核验声明覆盖各条。格式检查不能验证出版信息。"
             "核对后填写末三列，在待核对项中记录原文链接及差异。", "",
             "未引用条目为 " + ("、".join(map(str, unused)) or "无") + "。", ""]
    lines.extend(f"- {error}" for error in errors)
    lines.extend(["", "| 编号 | 短题 | 标识符 | 待核对项 | 核对人 | 核对日期 | 状态 |",
                  "|---|---|---|---|---|---|---|"])
    for no, title, venue in entries:
        key = (str(no), title.replace("|", "&#124;"), venue.replace("|", "&#124;"))
        fields = saved.pop(key, [TASKS, "", "", "待核验"])
        lines.append("| " + " | ".join([*key, *fields]) + " |")
    if saved:
        raise ValueError("文献身份变化，已保留原清单，请人工核对已有记录")
    path.write_text("\n".join(lines)+"\n", encoding="utf8", newline="\n")
    return entries, errors, unused


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    entries, errors, unused = run()
    print(f"共 {len(entries)} 条，未引用 {unused}，格式或引用错误 {len(errors)} 项")
    for error in errors:
        print(error)
    raise SystemExit(int(bool(errors)))
