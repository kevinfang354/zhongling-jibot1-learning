"""按匹配组比较前馈，第三组只评价复核。"""
from math import dist, hypot

from .common import BASE, analyze, compare, endpoint, flags, number, pulse, require

GROUPS, N = ("baseline", "feedforward", "preview"), 10
PRIMARY = "err2_p"
MIN_FK, MAX_XY, MIN_COS, MIN_DIFF, REL_DIFF = 2, 20, .8, 3, .4


def measure(r):
    flags(r.summary, "calibration_ok", "no_visual_move")
    row = endpoint(r)
    command = [pulse(x) for x in r.summary["command_p"]]
    require(len(command) == 6 and r.tags["stall_rule"], "缺指令或疑停定义")
    row.update(group=r.tags["group"], pair=r.tags["pair"], nominal=r.summary["nominal_p"],
               command=command, stall_rule=r.tags["stall_rule"], stall_ms=number(r.summary["stall_ms"]))
    require(row["stall_ms"] >= 0, "负疑停时长")
    if row["group"] == "preview":
        v = r.vision
        flags(v, "confirmed")
        require(type(v["preview_available"]) is bool, "缺预览结果")
        row.update(available=v["preview_available"], agreement=False)
        if v["vision_xy_mm"] is not None:
            x, y = map(number, v["vision_xy_mm"])
            a, b = map(number, v["relative_fk_xy_mm"])
            xy, fk = hypot(x, y), hypot(a, b)
            row.update(x_mm=x, y_mm=y, fk_x_mm=a, fk_y_mm=b,
                       agreement=(MIN_DIFF <= xy <= MAX_XY and fk >= MIN_FK
                                  and dist((x,y),(a,b)) <= max(MIN_DIFF, REL_DIFF*xy)
                                  and x*a+y*b >= MIN_COS*xy*fk))
        require(not row["available"] or row["agreement"], "预览与观测矛盾")
    return [row]


def evaluate(rows):
    ok, detail = compare(rows, GROUPS, N, PRIMARY)
    for r in rows:
        if r["group"] == "preview":
            other = next(x for x in rows if x["group"] == "feedforward" and x["pair"] == r["pair"])
            require(r["command"] == other["command"], "复核组前馈不同")
    third = [r for r in rows if r["group"] == "preview"]
    return ok, (detail + f"。仅复核组预览可用率 {sum(r['available'] for r in third)/N:.0%}，"
                f"两路一致率 {sum(r['agreement'] for r in third)/N:.0%}，未执行修正")


def run(base=BASE):
    return analyze("E3", "E3_ablation", measure, evaluate, base)


if __name__ == "__main__":
    print(run()[1])
