"""离线计算同一夹尖中点在各模型底座坐标系的高度及相对首帧变化。"""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from experiments.analysis.common import number, require
from experiments.contract import pose
from validate_model import CALIBRATION_FILE, CadScene, cad_angles, firmware_tip, fk_tip, load_axis_map


def heights(samples, calibration=CALIBRATION_FILE):
    require(samples and all(map(pose, samples)), "每帧须按 000–005 提供六个 500–2500 的整数 P")
    scene = CadScene()
    path = Path(calibration)
    axis_map = load_axis_map(path, scene.ranges)
    rows = []
    for sample in samples:
        pulses = dict(enumerate(sample))
        angles, sources = cad_angles(pulses, axis_map)
        row = dict(pulses=sample, sources=sources,
                   firmware_mm=number(firmware_tip(pulses)[2]),
                   cad_mm=number(fk_tip(scene, angles)[2]))
        rows.append(row)
        for key in ("firmware_mm", "cad_mm"):
            row["delta_"+key] = row[key]-rows[0][key]
    return dict(reference="夹尖中点，各模型底座轴与桌面交点为原点，+Z 向上，单位 mm，变化相对首帧",
                calibration=str(path) if path.is_file() else None,
                calibration_sha256=sha256(path.read_bytes()).hexdigest() if path.is_file() else None,
                frames=rows)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pulses", nargs=6, type=int, action="append", required=True,
                        help="依次给出 000–005 回读 P，每帧重复一次此选项")
    parser.add_argument("--calibration", type=Path, default=CALIBRATION_FILE)
    args = parser.parse_args(argv)
    try:
        result = heights(args.pulses, args.calibration)
        print(json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2))
    except (ValueError, OSError, KeyError, TypeError, OverflowError) as exc:
        parser.error(f"高度计算失败（{exc}）")


if __name__ == "__main__":
    main()
