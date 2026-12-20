"""只读检查相对链接、运行编号、参考文献和可重建的派生文件。"""
from importlib import import_module
from pathlib import Path
import re
import shutil
import sys
from tempfile import TemporaryDirectory
from unittest.mock import patch
from urllib.parse import unquote, urlsplit

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tools import check_refs, export_paper_assets

RUN = re.compile(r"(?<![A-Za-z0-9])(?:E0-\d+|E[1-6]-\d{8}T\d{6}-[a-fA-F0-9]+)(?![A-Za-z0-9])")
LINK = re.compile(r'(!?)\[[^\]\n]*\]\((<[^>]+>|(?:[^\s()]|\([^()]*\))+)(?:\s+"[^"]*")?\)')


def anchors(text):
    result = set(re.findall(r'(?:id|name)="([^"]+)"', text))
    for title in re.findall(r"^#{1,6}\s+(.+)$", text, re.M):
        title = re.sub(r"\[([^]]+)\]\([^)]+\)", r"\1", title)
        slug = re.sub(r"[^\w -]", "", title.strip().lower()).replace(" ", "-")
        i, name = 0, slug
        while name in result:
            i += 1
            name = f"{slug}-{i}"
        result.add(name)
    return result


def scan(root):
    base = root/"experiments"
    known = {d.name for top in ("E0", "runs") for d in (base/top).rglob("E*-*") if d.is_dir()}
    for table in (base/"tables").glob("*.csv"):
        known.update(RUN.findall(table.read_text("utf-8-sig")))
    errors = []
    for pattern in ("README.md", "docs/**/*.md", "experiments/**/*.md", "firmware/README.md"):
        for doc in sorted(root.glob(pattern)):
            if doc.match("docs/Codex_*"):
                continue
            source = doc.read_text("utf-8-sig")
            rel = doc.relative_to(root)
            for key in sorted(set(RUN.findall(source))-known):
                errors.append(f"{rel} 缺 run_id 来源 {key}")
            for image, raw in LINK.findall(re.sub(r"(?ms)^~~~.*?^~~~|^`{3}.*?^`{3}|`[^`\n]+`", "", source)):
                url = urlsplit(raw.strip("<>"))
                if url.scheme or url.netloc or url.path.startswith("/"):
                    continue
                dest = doc.parent/unquote(url.path) if url.path else doc
                if not dest.exists():
                    errors.append(f"{rel} 断链 {raw}")
                elif not image and url.fragment and dest.suffix.lower() == ".md":
                    if unquote(url.fragment).lower() not in anchors(dest.read_text("utf-8-sig")):
                        errors.append(f"{rel} 锚点不存在 {raw}")
    paper = root/"docs/paper"
    if paper.exists():
        docs = {p.name: p.read_text("utf8") for p in paper.glob("*.md") if p.name != check_refs.CHECKLIST}
        _, issues, _ = check_refs.audit(docs.get("related_work.md", ""), docs)
        errors.extend(issues)
    return errors


def compare(root, tmp, paths):
    return [f"生成物缺失或字节不同 {path}" for path in sorted(paths)
            if not (root/path).is_file() or not (tmp/path).is_file()
            or (root/path).read_bytes() != (tmp/path).read_bytes()]


def rebuild(root, tmp):
    from experiments.analysis import cost, observability, power, response

    base, work = root/"experiments", tmp/"experiments"
    work.mkdir()
    (tmp/"docs/reviews").mkdir(parents=True)
    shutil.copyfile(root/"servo_fixture99.json", tmp/"servo_fixture99.json")
    # response 的原始数据仍从 BASE 读，固定的报告及表格路径只重定向到临时目录。
    with patch.object(response, "ROOT", tmp), patch.object(response, "TABLE", work/"tables"), \
            patch.object(response, "BASE", base):
        response.report(response.load())
    cost.run(base/"templates/C1_cost.json", work/"tables")
    with patch.object(power, "BASE", work), patch.object(observability, "BASE", base):
        power.run(tmp)
        observability.run(tmp)
    for folder in ("runs", "E0"):
        if (base/folder).exists():
            shutil.copytree(base/folder, work/folder)
    skipped = []
    for n in range(1, 7):
        exp = f"E{n}"
        if (any((work/"runs"/exp).glob("*")) or any((work/"runs").glob(exp+"-*"))
                or any((base/"tables").glob(exp+"_*.csv"))):
            import_module(f"experiments.analysis.e{n}").run(work)
        else:
            skipped.append(exp)
    export_paper_assets.export(work, tmp/"docs/paper/tables")
    paths = {p.relative_to(tmp) for folder in ("experiments/tables", "experiments/figures",
                                              "docs/reviews", "docs/paper/tables")
             for p in (tmp/folder).glob("*") if p.is_file()}
    paths.update(p.relative_to(root) for p in (root/"docs/paper/tables").glob("*.md"))
    return paths, skipped


def check(root=ROOT):
    errors = scan(root)
    with TemporaryDirectory() as directory:
        tmp = Path(directory)
        paths, skipped = rebuild(root, tmp)
        errors.extend(compare(root, tmp, paths))
        print(f"逐字节比对 {len(paths)} 项。未纳入自动比对（无运行和现存表）{'、'.join(skipped) or '无'}")
    return errors


if __name__ == "__main__":
    try:
        issues = check()
    except (OSError, ValueError, KeyError) as error:
        issues = [f"重建失败 {error}"]
    for issue in issues:
        print(issue)
    print(f"文档检查 {len(issues)} 项问题")
    raise SystemExit(bool(issues))
