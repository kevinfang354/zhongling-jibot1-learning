"""只读校验一次运行。失败目录保留，不能据此删样。"""
import argparse
import json
import math
from pathlib import Path

from .contract import check, FIELDS
from .recorder import BASE


def finite(value):
    x = float(value)
    if not math.isfinite(x):
        raise ValueError("禁止 NaN 或无穷大")
    return x


def unique(items):
    result = dict(items)
    if len(result) != len(items):
        raise ValueError("重复 JSON 键")
    return result


def loads(raw):
    return json.loads(raw, parse_constant=finite, parse_float=finite, object_pairs_hook=unique)


def validate(run_dir, experiment=None) -> list[str]:
    folder = Path(run_dir)
    files, errors = {}, []
    for name in ("meta.json", "commands.jsonl", "trace.jsonl", "vision.json", "summary.json",
                 "recording.json"):
        path = folder/name
        meta = files.get("meta.json")
        old = (experiment or (meta.get("experiment") if isinstance(meta, dict) else None)) == "E0"
        try:
            if old and name == "recording.json":
                files[name] = loads((BASE.parent/"servo_fixture99.json").read_text("utf8"))["points"]
            elif name.endswith(".jsonl"):
                files[name] = [loads(line) for line in path.read_text("utf8").splitlines()]
            else:
                files[name] = loads(path.read_text("utf8"))
        except FileNotFoundError:
            errors.append(f"缺文件 {name}" + ("，运行异常" if name == "summary.json" else ""))
        except (OSError, ValueError, RecursionError, KeyError, TypeError) as exc:
            errors.append(f"{name} 读取错误（{exc}）")
    return errors or check(folder, files, experiment)


def main():
    parser = argparse.ArgumentParser(description="只读检查运行目录，E0 仅核对历史合同")
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--experiment", choices=["E0", *FIELDS])
    args = parser.parse_args()
    errors = validate(args.run_dir, args.experiment)
    print("\n".join(errors) if errors else "单次合同通过（E0 仅历史核对），不授权运动")
    return int(bool(errors))


if __name__ == "__main__":
    raise SystemExit(main())
