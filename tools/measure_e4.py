"""从竖直标尺的桌面零刻度和已知上刻度离线测高。"""
import argparse
from hashlib import sha256
from io import BytesIO
import json
from pathlib import Path
import sys

from PIL import Image

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from experiments.analysis.common import flags, number, require
from experiments.analysis.e4 import TIMES
from experiments.recorder import dump
from experiments.validate_run import loads
from jibot.config import FLOOR_MM

CHECKS = ("same_plane", "fixed_view", "zero_stable", "clearance_verified")


def point(frame, key, height):
    y, u = map(number, frame[key])
    require(0 <= y < height and u > 0, f"{key} 须在画面内并给出正的像素误差界")
    return y, u


def measure(source):
    source = Path(source)
    root = source.resolve().parent
    data = loads(source.read_text("utf-8-sig"))
    return from_marks(data, root)


def from_marks(data, root, models=None):
    flags(data, *CHECKS)
    span = number(data["span_mm"])
    require(span > 0, "span_mm 须为正")
    frames = data["frames"]
    require(isinstance(frames, list) and tuple(f["s"] for f in frames) == TIMES
            and all(type(f["s"]) is int for f in frames), "时点须按 0/1/5/10/30 s 排列")
    if models is not None:
        require(len(models) == len(frames), "模型帧数不符")
        frames = [dict(f, firmware_mm=m["firmware_mm"], cad_mm=m["cad_mm"])
                  for f, m in zip(frames, models)]
    rows, seen = [], set()
    for f in frames:
        path = Path(f["image"])
        require(not path.anchor and ".." not in path.parts, "须使用标注目录内相对路径")
        path = (root/path).resolve()
        require(path.is_relative_to(root) and path not in seen, "帧路径越界或重复")
        seen.add(path)
        raw = path.read_bytes()
        with Image.open(BytesIO(raw)) as im:
            im.load()
            if not rows:
                size = im.size
            require(im.size == size, "画幅变化")
        (z, uz), (a, ua), (y, uy) = [point(f, k, size[1]) for k in ("zero", "upper", "tip")]
        d, h = z-a, z-y
        ud, uh = uz+ua, uz+uy
        require(d > ud and h > uh, "刻度倒置、零位或工具高度无法分辨")
        scale = number(span/d)
        value = number(h*scale)
        # 分子分母共享零点，分别取最坏界以避免低估，不假设独立正态误差。
        lo, hi = (h-uh)*span/(d+ud), (h+uh)*span/(d-ud)
        u = number(max(value-lo, hi-value))
        firmware = number(f["firmware_mm"])
        require(firmware >= FLOOR_MM and u > 0, "模型预留不足或误差界无效")
        rows.append(dict(s=f["s"], image=path.relative_to(root).as_posix(),
                         sha256=sha256(raw).hexdigest(), mm_per_px=scale, uncertainty_mm=u,
                         ruler_mm=value, delta_ruler_mm=value-(rows[0]["ruler_mm"] if rows else value),
                         firmware_mm=firmware, cad_mm=number(f["cad_mm"])))
    bound = max(r["uncertainty_mm"] for r in rows)
    require(all(r["ruler_mm"] > bound for r in rows), "高度未超过全程量具界")
    result = {k: data[k] for k in CHECKS}
    if "synthetic" in data:
        require(type(data["synthetic"]) is bool, "synthetic 应为布尔值")
        result["synthetic"] = data["synthetic"]
    return dict(result, frames=rows, mm_per_px=rows[0]["mm_per_px"], uncertainty_mm=bound)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("--run", type=Path, help="标注所在运行目录，仅新建 vision.json")
    args = parser.parse_args()
    try:
        result = measure(args.source)
        if args.run:
            require(args.run.resolve() == args.source.resolve().parent, "标注须放在运行目录内")
            dump(args.run/"vision.json", result)
        else:
            print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
    except (OSError, ValueError, TypeError, KeyError, OverflowError, AttributeError) as exc:
        parser.error(f"测高输入无效（{exc}）")


if __name__ == "__main__":
    main()
