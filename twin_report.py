"""只读汇总实验与论文产物，供网页面板展示。

只读取固定的目录（experiments/、docs/），不连接串口或相机、不写任何文件。
数据缺失或损坏时保留条目并给出错误，不抛出到 HTTP 处理线程。
"""
from __future__ import annotations

import csv
import json
import subprocess
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parent
MAX_TABLE_ROWS = 400
MAX_FIGURE_CHARS = 200_000
EXPERIMENTS = ("E1", "E2", "E3", "E4", "E5", "E6")


def _mtime(path: Path) -> str | None:
    try:
        return datetime.fromtimestamp(path.stat().st_mtime, timezone.utc).isoformat(timespec="seconds")
    except OSError:
        return None


def _git(base: Path, *args: str) -> str | None:
    try:
        return subprocess.check_output(
            ["git", "--no-optional-locks", *args], cwd=base, text=True,
            stderr=subprocess.DEVNULL, timeout=4, encoding="utf-8", errors="replace").strip()
    except (OSError, subprocess.SubprocessError):
        return None


def _table(csv_path: Path) -> dict:
    try:
        text = csv_path.read_text(encoding="utf-8-sig")
    except (OSError, UnicodeDecodeError) as exc:
        return dict(name=csv_path.stem, file=csv_path.name, columns=[], rows=0, preview=[],
                    truncated=False, md=None, modified=_mtime(csv_path), error=f"读取失败：{exc}")
    parsed = list(csv.reader(text.splitlines()))
    columns, body = (parsed[0], parsed[1:]) if parsed else ([], [])
    md_path = csv_path.with_suffix(".md")
    md = md_path.read_text(encoding="utf-8", errors="replace") if md_path.is_file() else None
    return dict(name=csv_path.stem, file=csv_path.name, columns=columns, rows=len(body),
                preview=body[:MAX_TABLE_ROWS], truncated=len(body) > MAX_TABLE_ROWS,
                md=md, modified=_mtime(csv_path), error=None)


def _table_entries(base: Path) -> list[dict]:
    folder = base / "experiments" / "tables"
    if not folder.is_dir():
        return []
    return [_table(path) for path in sorted(folder.glob("*.csv"))]


def _figures(base: Path) -> list[dict]:
    folder = base / "experiments" / "figures"
    if not folder.is_dir():
        return []
    entries = []
    for path in sorted(folder.glob("*.svg")):
        try:
            svg = path.read_text(encoding="utf-8", errors="replace")
        except OSError:
            continue
        entries.append(dict(name=path.stem, file=path.name, svg=svg[:MAX_FIGURE_CHARS],
                            truncated=len(svg) > MAX_FIGURE_CHARS, modified=_mtime(path)))
    return entries


def _run(base: Path, experiment: str, folder: Path) -> dict:
    errors: list[str] = []
    status, reason, synthetic, pose = "缺 summary.json", "", False, None
    try:
        summary = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
        status = str(summary.get("status", "未知"))
        reason = str(summary.get("reason") or "")
    except (OSError, ValueError, AttributeError) as exc:
        errors.append(f"summary.json 不可读：{exc}")
    try:
        meta = json.loads((folder / "meta.json").read_text(encoding="utf-8"))
        tags = meta.get("tags") if isinstance(meta.get("tags"), dict) else {}
        settings = meta.get("settings") if isinstance(meta.get("settings"), dict) else {}
        synthetic = bool(tags.get("synthetic") or settings.get("synthetic"))
        pose = str(tags["pose"]) if tags.get("pose") is not None else None
    except (OSError, ValueError, AttributeError) as exc:
        errors.append(f"meta.json 不可读：{exc}")
    try:
        from experiments.validate_run import validate
        contract = list(validate(folder, experiment))
    except Exception as exc:  # noqa: BLE001 - 页面只展示校验失败，不中断
        contract = [f"校验器异常：{type(exc).__name__}: {exc}"]
    return dict(experiment=experiment, run_id=folder.name, status=status, reason=reason[:300],
                pose=pose, synthetic=synthetic, vision=(folder / "vision.json").is_file(),
                valid=not errors and not contract, errors=(errors + contract)[:8],
                modified=_mtime(folder))


def _runs(base: Path) -> list[dict]:
    runs_dir = base / "experiments" / "runs"
    if not runs_dir.is_dir():
        return []
    found: list[tuple[str, Path]] = []
    for experiment in EXPERIMENTS:
        folder = runs_dir / experiment
        if folder.is_dir():
            found += [(experiment, path) for path in sorted(folder.iterdir()) if path.is_dir()]
        found += [(experiment, path) for path in sorted(runs_dir.glob(experiment + "-*")) if path.is_dir()]
    return [_run(base, experiment, folder) for experiment, folder in found]


def _names(folder: Path, pattern: str, limit: int = 40) -> list[str]:
    if not folder.is_dir():
        return []
    return [path.name for path in sorted(folder.glob(pattern))][:limit]


def _documents(base: Path) -> list[str]:
    docs = base / "docs"
    names: list[str] = []
    for rel in ("paper", "reviews", "protocols"):
        folder = docs / rel
        if folder.is_dir():
            names += [f"docs/{rel}/{path.name}" for path in sorted(folder.glob("*.md"))]
    return names[:60]


def snapshot(base: Path | str = ROOT) -> dict:
    base = Path(base)
    tables = _table_entries(base)
    figures = _figures(base)
    runs = _runs(base)
    paper_tables = _names(base / "docs" / "paper" / "tables", "*.md")
    commit = _git(base, "rev-parse", "--short", "HEAD")
    dirty = bool(_git(base, "status", "--porcelain"))
    return dict(
        generated_at=datetime.now(timezone.utc).isoformat(timespec="seconds"),
        notice="只读汇总：数据来自 experiments/ 与 docs/，不连接串口、不下发指令。",
        commit=commit, dirty=dirty, tables=tables, figures=figures, runs=runs,
        paper_tables=paper_tables, documents=_documents(base),
        summary=dict(tables=len(tables), figures=len(figures), runs=len(runs),
                     valid_runs=sum(1 for run in runs if run["valid"]),
                     paper_tables=len(paper_tables)))
