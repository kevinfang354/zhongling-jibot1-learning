"""离线报告的输入与输出边界。"""
import json
from pathlib import Path
import tempfile

from axis_bias import unique

ROOT = Path(__file__).resolve().parents[1]


def read_json(path):
    return json.loads(Path(path).read_text("utf-8-sig"), object_pairs_hook=unique)


def output_path(path):
    path = Path(path)
    if path.drive.startswith("\\\\"):
        raise ValueError("离线报告不接受网络路径")
    dest = path.resolve()
    logs = ROOT / "logs"
    temp = Path(tempfile.gettempdir()).resolve()
    if not (logs in dest.parents or (temp in dest.parents and ROOT not in dest.parents and dest != ROOT)):
        raise ValueError("仅允许写到 logs/ 或系统临时目录下的新路径")
    return dest


def output_dir(path):
    dest = output_path(path)
    dest.mkdir(parents=True, exist_ok=False)
    return dest


def save(path, data, markdown):
    payload = json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False)
    dest = output_dir(path)
    (dest/"summary.json").write_text(payload+"\n", encoding="utf8")
    (dest/"report.md").write_text(markdown, encoding="utf8")
    return dest
