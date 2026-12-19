"""只从侧视标定文件生成未冻结的 E5 候选，标准输出不写 run。"""
import argparse
import csv
from hashlib import sha256
import io
import json
import math
from pathlib import Path

INTERVALS = 3
QUANTILE = .99
GAP_FACTOR = 1.5


def number(x):
    if type(x) not in (float, int) or not math.isfinite(x):
        raise ValueError("需要有限数值")
    return x


def read_csv(raw):
    rows = list(csv.DictReader(io.StringIO(raw)))
    if not rows:
        raise ValueError("标定表为空")
    data = {}
    for key in ("fps", "windows_ms", "mm_per_px", "known_displacement_mm", "synthetic"):
        if any(r.get(key) != rows[0].get(key) for r in rows):
            raise ValueError(f"{key} 列不一致")
        if rows[0].get(key):
            data[key] = json.loads(rows[0][key])
    data["samples"] = [[float(r["t_ms"]), float(r["x_px"])] for r in rows]
    return data


def derive(path):
    path = Path(path)
    raw = path.read_bytes()
    content = raw.decode("utf-8-sig")
    data = read_csv(content) if path.suffix.lower() == ".csv" else json.loads(content)
    fps = number(data["fps"])
    if fps <= 0:
        raise ValueError("帧率必须为正")
    period = 1000/fps
    gap = GAP_FACTOR*period
    pause = INTERVALS*period
    samples = [(number(t), number(x)) for t, x in data["samples"]]
    if len(samples) <= INTERVALS or samples[0][0] < 0:
        raise ValueError("静止段帧数不足或时间为负")
    if any(not .5*period <= b[0]-a[0] <= gap for a, b in zip(samples, samples[1:])):
        raise ValueError("静止段非恒帧率、时间倒退或丢帧")
    windows = data["windows_ms"]
    end = 0
    if not isinstance(windows, list) or not windows:
        raise ValueError("须预登记运动窗")
    for a, b in windows:
        if number(a) < end or number(b)-a < pause:
            raise ValueError("运动窗重叠、越界或过短")
        end = b
    spans = []
    for i in range(len(samples)-INTERVALS):
        xs = [x for _, x in samples[i:i+INTERVALS+1]]
        spans.append(max(xs)-min(xs))
    rank = math.ceil(QUANTILE*len(spans))
    q = sorted(spans)[rank-1]
    basis = dict(source_sha256=sha256(raw).hexdigest(), fps=fps, frames=len(samples),
                 span_count=len(spans), quantile=QUANTILE, rank=rank, quantile_px=q,
                 formula="连续四帧极差的最近秩 P99 向上取整，最短 3 帧间隔，最大间隔 1.5 帧",
                 synthetic=data.get("synthetic", False))
    for key in ("mm_per_px", "known_displacement_mm"):
        if key in data:
            if number(data[key]) <= 0:
                raise ValueError(f"{key} 必须为正")
            basis[key] = data[key]
    return dict(span_px=math.ceil(q), min_pause_ms=pause, max_gap_ms=gap,
                windows_ms=windows, frozen=False, basis=basis)


def main():
    parser = argparse.ArgumentParser(description="离线生成 E5 侧视候选规则，仍暂缓")
    parser.add_argument("source", type=Path, help="JSON 或 CSV 标定描述")
    args = parser.parse_args()
    try:
        print(json.dumps(derive(args.source), ensure_ascii=False, indent=2, allow_nan=False))
    except (ValueError, OSError, KeyError, TypeError, OverflowError, csv.Error) as exc:
        parser.error(f"标定输入无效（{exc}）")


if __name__ == "__main__":
    main()
