"""E1 静态曲线，按指令 P 分段线性插值，仅在双重覆盖内反解。"""
from bisect import bisect_left
import json
import math
from pathlib import Path


def _number(x):
    return type(x) in (int, float) and -2500 <= x <= 2500


def validate(table):
    if not (isinstance(table, dict) and type(table.get("schema")) is int and table["schema"] == 1
            and isinstance(table.get("axes"), dict) and table["axes"]):
        raise ValueError("偏置表须为 schema 1，axes 不得为空")
    for key, curve in table["axes"].items():
        if key not in {f"{i:03}" for i in range(6)} or not isinstance(curve, dict):
            raise ValueError("偏置表轴键须为 000–005")
        x = curve.get("targets")
        if not (isinstance(x, list) and len(x) >= 2
                and all(type(p) is int and 500 <= p <= 2500 for p in x)
                and all(a < b for a, b in zip(x, x[1:]))
                and curve.get("range") == [x[0], x[-1]]
                and all(type(p) is int for p in curve["range"])):
            raise ValueError(f"{key} 偏置表须有严格递增的脉冲及对应覆盖区间")
        for name in ("bias_pos", "bias_neg"):
            bias = curve.get(name)
            if not (isinstance(bias, list) and len(bias) == len(x) and all(map(_number, bias))):
                raise ValueError(f"{key} {name} 须为等长有限偏置数组")
            y = [p+b for p, b in zip(x, bias)]
            if not (500 <= y[0] and y[-1] <= 2500 and all(a < b for a, b in zip(y, y[1:]))):
                raise ValueError(f"{key} {name} 回读曲线须在脉冲范围内严格递增")
    return table


def unique(items):
    obj = dict(items)
    if len(obj) != len(items):
        raise ValueError("偏置参数含重复键")
    return obj


def load(path):
    try:
        return validate(json.loads(Path(path).read_text("utf-8-sig"), object_pairs_hook=unique))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"偏置表读取失败（{exc}）") from exc


def _interpolate(x, y, p):
    i = max(1, bisect_left(x, p))
    return y[i-1] + (p-x[i-1])*(y[i]-y[i-1])/(x[i]-x[i-1])


def command(table, axis, desired, direction):
    """同时限制期望和指令。整数解预测误差超过 1 P 时拒绝。"""
    if type(axis) is not int or axis not in range(6) or type(direction) is not int or direction not in (-1, 1):
        raise ValueError("偏置反解须指定 0–5 轴与 ±1 方向")
    curve = validate(table)["axes"].get(f"{axis:03}")
    if curve is None or not _number(desired):
        return None
    x = curve["targets"]
    y = [p+b for p, b in zip(x, curve["bias_pos" if direction > 0 else "bias_neg"])]
    if not (x[0] <= desired <= x[-1] and y[0] <= desired <= y[-1]):
        return None
    solution = _interpolate(y, x, desired)
    error, result = min((abs(_interpolate(x, y, p)-desired), p)
                        for p in (math.floor(solution), math.ceil(solution)) if x[0] <= p <= x[-1])
    return result if error <= 1 else None
