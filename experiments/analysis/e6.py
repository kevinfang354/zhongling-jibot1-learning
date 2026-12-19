"""首次个案只做描述，重复运行不得替换失败。"""
from math import hypot

from .common import BASE, analyze, endpoint, flags, number, require

N = 1
CHECKS = ("jaw_verified", "return_authorized", "no_contact", "no_slip", "returned_with_block")
VISION = ("four_points_stable", "unique_yellow", "hover_aligned", "confirmed")


def measure(r):
    flags(r.summary, *CHECKS)
    flags(r.vision, *VISION)
    x, y = map(number, r.vision["offset_xy_mm"])
    require(r.vision["final_location"] and r.tags["cell"] and r.tags["template_id"], "缺位置或模板证据")
    return [dict(endpoint(r), template=r.tags["template_id"], cell=r.tags["cell"],
                 x_mm=x, y_mm=y, offset_mm=hypot(x, y), location=r.vision["final_location"])]


def evaluate(rows):
    require(len(rows) == N, "首次试验只能有一例")
    row = rows[0]
    return True, (f"首次在 {row['cell']} 带回，平面偏差 {row['offset_mm']:.3g} mm，"
                  f"最终位置 {row['location']}，仅为单例，不能估计成功率")


def run(base=BASE):
    return analyze("E6", "E6_grasp", measure, evaluate, base)


if __name__ == "__main__":
    print(run()[1])
