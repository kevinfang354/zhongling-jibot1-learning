"""Locate the existing Jibot1 Chessboard Lab project and expose its reusable modules.

The sim2real tools live outside the original project and only read from it.
Set JIBOT1_LAB if the project folder moves.
"""

import os
import sys
from pathlib import Path

DEFAULT_LAB = Path(
    r"C:\Users\26766\Documents\Codex\2026-11-18\https-mp-weixin-qq-com-s\outputs\Jibot1_Chessboard_Lab")


def _resolve():
    candidate = Path(os.environ.get("JIBOT1_LAB", str(DEFAULT_LAB))).expanduser()
    if not (candidate / "live_scene.py").is_file():
        raise SystemExit(
            f"找不到 Jibot1 Chessboard Lab 项目：{candidate}\n"
            "请把环境变量 JIBOT1_LAB 指向包含 live_scene.py 的目录。")
    return candidate.resolve()


LAB = _resolve()
if str(LAB) not in sys.path:
    sys.path.insert(0, str(LAB))
