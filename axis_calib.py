"""停稳回读标定。只在对应方向、实测覆盖区间内反解。"""
from collections import defaultdict
from statistics import median
from math import isfinite
from bisect import bisect_left


def fit(probes):
    """输入 (轴, 方向 ±1, 指令, 三次停稳读数)。不稳定或非单调时拒绝。"""
    bins = defaultdict(lambda: defaultdict(list))
    for axis, direction, command, reads in probes:
        if (axis not in range(6) or direction not in (-1, 1) or len(reads) != 3
                or not all(isfinite(p) and 500 <= p <= 2500 for p in [command, *reads])
                or max(reads)-min(reads) > 3):
            raise ValueError("探针参数无效或未停稳")
        bins[axis, direction][command].append(median(reads))
    return from_medians(bins)


def from_medians(bins):
    """按各指令的多轮中位数拟合，也供仅存摘要的历史分析。"""
    curves = {}
    for key, data in bins.items():
        points = [(p, median(data[p])) for p in sorted(data)]
        if len(points) < 2:
            continue
        if any(a[1] >= b[1] for a, b in zip(points, points[1:])):
            raise ValueError(f"{key} 标定曲线不可逆，请检查回差与限位")
        curves[key] = points
    return curves


def inverse(curves, axis, target, previous):
    direction = (int(target) > int(previous)) - (int(target) < int(previous))
    pts = curves.get((axis, direction), ())
    if not pts or not pts[0][1] <= target <= pts[-1][1]:
        return None
    i = max(1, bisect_left([y for _, y in pts], target))
    (a, x), (b, y) = pts[i-1:i+1]
    return round(a + (target-x)*(b-a)/(y-x))


def compensate(poses, curves):
    result = poses.copy()
    for i in range(1, len(poses)):
        for axis, target in enumerate(poses[i]):
            prev = poses[i-1, axis]
            if prev == target:
                result[i, axis] = result[i-1, axis]
                continue
            cmd = inverse(curves, axis, target, prev)
            if cmd is None:
                if any(j == axis for j, _ in curves):
                    raise ValueError(f"{axis:03d} 方向或目标不在标定覆盖区")
                continue
            if (cmd-result[i-1, axis])*(target-prev) <= 0 or not 500 <= cmd <= 2500:
                raise ValueError(f"{axis:03d} 补偿导致停段、换向或越界")
            result[i, axis] = cmd
    return result


def reviewed(data):
    """实机入口只接收人工复核的双向完整探针。"""
    if data.get("approved") is not True:
        raise ValueError("缺少探针人工复核")
    rows = data["probes"]
    curves = fit(rows)
    for axis in {row[0] for row in rows}:
        for sign in (-1, 1):
            pts = curves.get((axis, sign), [])
            if not 9 <= len(pts) <= 11 or any(
                    sum(row[:3] == [axis, sign, p] for row in rows) < 2 for p, _ in pts):
                raise ValueError("每轴正反向均需 9–11 点，每点至少两次")
    if not curves:
        raise ValueError("探针为空")
    return curves
