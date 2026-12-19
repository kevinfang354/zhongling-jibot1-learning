"""将 runs/E* 原件复制到独立新目录，按 SHA256 复核清单。"""
import argparse
from datetime import datetime, timezone
from hashlib import file_digest
from pathlib import Path
import re
import shutil
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from experiments.analysis.common import BASE, require
from experiments.recorder import dump
from experiments.validate_run import loads


def inventory(root):
    dirs, files = [], []

    def visit(path):
        require(not path.is_symlink() and not path.is_junction(), f"拒绝链接或联接点 {path}")
        if path.is_dir():
            dirs.append(path.relative_to(root))
            for child in sorted(path.iterdir()):
                visit(child)
        else:
            require(path.is_file(), f"无法归档特殊文件 {path}")
            files.append(path.relative_to(root))

    for path in sorted(root.iterdir()):
        if path.name.startswith("E") and path.is_dir():
            visit(path)
    require(files, "未找到可备份的 E* 运行文件")
    return dirs, files


def digest(path):
    with path.open("rb") as stream:
        return file_digest(stream, "sha256").hexdigest()


def backup(runs, destination, name, *, dry_run=False):
    runs, destination = Path(runs).resolve(), Path(destination).resolve()
    require(runs.is_dir() and destination.is_dir(), "须先准备运行目录和独立备份目录")
    require(re.fullmatch(r"[A-Za-z0-9_-]+", name), "备份名仅限字母、数字、下划线和连字符")
    target = destination/name
    require(not destination.is_relative_to(runs) and not runs.is_relative_to(target),
            "备份须与原件目录独立")
    if target.exists() or target.is_symlink() or target.is_junction():
        raise FileExistsError(f"目标已存在，拒绝覆盖 {target}")
    dirs, files = inventory(runs)
    if dry_run:
        for path in files:
            print(f"{runs/path} → {target/path}")
        return target

    target.mkdir()
    for path in dirs:
        (target/path).mkdir()
    hashes = {}
    for path in files:
        with (runs/path).open("rb") as src, (target/path).open("xb") as dst:
            shutil.copyfileobj(src, dst)
        hashes[path.as_posix()] = digest(target/path)
    manifest = target/"manifest.json"
    dump(manifest, dict(algorithm="sha256", files=hashes))
    saved = loads(manifest.read_text("utf8"))
    require(saved == dict(algorithm="sha256", files=hashes), "清单回读不一致")
    require(inventory(runs) == inventory(target) == (dirs, files), "备份期间目录内容发生变化")
    for path in files:
        require(digest(runs/path) == saved["files"][path.as_posix()] == digest(target/path),
                f"原件、清单与副本不一致 {path}")
    return target


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=Path, default=BASE/"runs")
    parser.add_argument("--backup", type=Path, required=True, help="已存在的独立备份目录")
    parser.add_argument("--name", default=datetime.now(timezone.utc).strftime("runs-%Y%m%dT%H%M%SZ"))
    parser.add_argument("--dry-run", action="store_true", help="只列出拟复制文件")
    args = parser.parse_args(argv)
    try:
        folder = backup(args.runs, args.backup, args.name, dry_run=args.dry_run)
        if not args.dry_run:
            print(f"备份和 SHA256 复核完成 {folder}")
    except (OSError, ValueError) as exc:
        print(f"备份未通过（{exc}），保留现场并检查，勿将残缺副本视为有效备份")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
