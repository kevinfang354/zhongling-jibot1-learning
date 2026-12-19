"""逐帧点选 E4 标尺与夹尖。只读运行目录内的五张原图。"""
import argparse
from hashlib import sha256
from io import BytesIO
import os
from pathlib import Path
import sys

from PIL import Image, ImageDraw, ImageFont

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from experiments.analysis.common import flags, number, require
from experiments.analysis.e4 import TIMES
from experiments.recorder import dump
from experiments.validate_run import loads, validate
from tools import e4_finalize, e4_fk, measure_e4

POINTS = {"zero": "桌面零刻度", "upper": "已知上刻度", "tip": "夹尖中点"}
QUESTIONS = ("标尺与夹尖同平面", "视角固定", "桌面零位稳定", "实物净空已独立核实")


def marked(image, points):
    copy = image.convert("RGB")
    draw = ImageDraw.Draw(copy)
    for (x, y), color in zip(points, ("red", "blue", "orange")):
        draw.ellipse((x-6, y-6, x+6, y+6), outline=color, width=2)
        draw.line((x-9, y, x+9, y), fill=color)
    return copy


def click(image, s):
    if sys.platform.startswith("linux"):
        require(os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY"), "无图形显示环境，无法点选")
    import cv2
    import numpy as np

    window = "E4"
    points = []
    ratio = min(1, 1200/image.width, 720/image.height)
    size = tuple(max(1, round(v*ratio)) for v in image.size)
    try:
        font = ImageFont.truetype("msyh.ttc", 18)
    except OSError:
        font = None

    def mouse(event, x, y, *_):
        if event == cv2.EVENT_RBUTTONDOWN and points:
            points.pop()
        elif event == cv2.EVENT_LBUTTONDOWN and len(points) < 3 and 0 <= x < size[0] and 0 <= y < size[1]:
            points.append((x*image.width//size[0], y*image.height//size[1]))

    try:
        cv2.namedWindow(window, cv2.WINDOW_AUTOSIZE)
        cv2.setMouseCallback(window, mouse)
        previous = None
        while True:
            if previous != points:
                previous = points.copy()
                prompt = list(POINTS.values())[len(points)] if len(points) < 3 else "回车接受"
                hint = f"{s} 秒  {prompt}    右键撤销    ESC 中止"
                print(hint, flush=True)
                view = Image.new("RGB", (max(480, size[0]), size[1]+36))
                view.paste(marked(image, points).resize(size))
                if font:
                    ImageDraw.Draw(view).text((5, size[1]+3), hint, font=font, fill="white")
                cv2.imshow(window, cv2.cvtColor(np.asarray(view), cv2.COLOR_RGB2BGR))
            key = cv2.waitKey(30) & 255
            if key == 27 or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                raise ValueError("已中止点选，未保存")
            if key in (10, 13) and len(points) == 3:
                return points
    except cv2.error as exc:
        raise ValueError(f"OpenCV 窗口不可用，请核对显示环境和 GUI 支持（{exc}）") from exc
    finally:
        try:
            cv2.destroyWindow(window)
        except cv2.error:
            pass


def positive(prompt):
    value = number(float(input(prompt+"（正数） ")))
    require(value > 0, "刻度跨度与各点误差界均须为正")
    return value


def mark(folder, names, review=None, *, picker=click):
    folder = Path(folder).resolve()
    target = folder/"E4_marks.json"
    if target.exists() or target.is_symlink():
        raise FileExistsError("E4_marks.json 已存在，禁止覆盖")
    require(validate(folder, "E4") == ["缺文件 vision.json"], "须为待组装的 E4 运行")
    meta = e4_finalize.read_json(folder/"meta.json")
    summary = e4_finalize.read_json(folder/"summary.json")
    require(meta["experiment"] == "E4" and meta["run_id"] == folder.name and meta["tags"]["pose"]
            and summary["status"] == "ok" and summary["estop"] is False
            and summary["safety_ok"] is True, "身份或采集安全检查未通过")
    if review is not None:
        review = Path(review).resolve()
        require(not review.is_relative_to(folder) and not review.exists(), "复核须指定运行目录外的新目录")
    require(len(names) == len(TIMES), "须按 0/1/5/10/30 秒提供五张原图")
    images = {}
    for name in names:
        path = Path(name)
        require(not path.anchor and ".." not in path.parts, "请输入运行目录内的相对路径")
        path = (folder/path).resolve()
        require(path.is_relative_to(folder) and path.is_file() and path not in images, "原图缺失、越界或重复")
        raw = path.read_bytes()
        with Image.open(BytesIO(raw)) as image:
            images[path] = image.convert("RGB"), sha256(raw).hexdigest()
    require(len({im.size for im, _ in images.values()}) == 1, "画幅变化")
    print("姿态", meta["tags"]["pose"])
    checks = {}
    for key, question in zip(measure_e4.CHECKS, QUESTIONS, strict=True):
        checks[key] = input(question+"？（是/否） ").strip() == "是"
        require(checks[key], question+" 未确认，拒绝生成")
    flags(checks, *measure_e4.CHECKS)
    data = dict(checks, synthetic=meta["tags"].get("synthetic", False),
                span_mm=positive("两刻度间距 mm"), frames=[])
    selections = []
    for s, (path, (image, digest)) in zip(TIMES, images.items(), strict=True):
        print(f"{s} 秒 {path.name}，依次左击零刻度、上刻度、夹尖，回车接受，ESC 中止")
        points = picker(image, s)
        frame = dict(s=s, image=path.relative_to(folder).as_posix())
        for (key, label), (x, y) in zip(POINTS.items(), points, strict=True):
            require(0 <= number(x) < image.width and 0 <= number(y) < image.height, "点选越界")
            frame[key] = [y, positive(f"{s} 秒 {label} 像素误差上界（含缩放误差）")]
        selections.append(points)
        data["frames"].append(frame)
    reads = [loads(line) for line in (folder/"trace.jsonl").read_text("utf8").splitlines()]
    models = e4_fk.heights(e4_finalize.samples(reads))
    vision = measure_e4.from_marks(data, folder, models["frames"])
    require([f["sha256"] for f in vision["frames"]] == [d for _, d in images.values()], "点选期间原图改变")
    if review is not None:
        review.mkdir(parents=True)
        for s, (im, _), points in zip(TIMES, images.values(), selections, strict=True):
            with (review/f"{s}s.png").open("xb") as f:
                marked(im, points).save(f, "PNG")
    dump(target, data)
    return target


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("images", nargs=5, help="按 0/1/5/10/30 秒给出相对路径")
    parser.add_argument("--review", type=Path)
    args = parser.parse_args(argv)
    try:
        print(mark(args.run, args.images, args.review))
    except (ImportError, OSError, ValueError, KeyError, TypeError, EOFError, KeyboardInterrupt) as exc:
        print(f"标注未完成，请核对图片、输入与显示环境（{exc}）")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
