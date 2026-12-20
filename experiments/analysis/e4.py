"""比较同一工具点相对锁定时的变化，不从模型推断实测高度。"""
from html import escape
from statistics import median

from jibot.config import FLOOR_MM
from .common import BASE, analyze, describe, flags, number, require

TIMES = (0, 1, 5, 10, 30)
POSES, AXES, SPAN_P = range(6, 10), (1, 2, 3), 5
SOURCES = ("ruler", "firmware", "cad")


def measure(r):
    v = r.vision
    flags(v, "same_plane", "fixed_view", "zero_stable", "clearance_verified")
    u = number(v["uncertainty_mm"])
    require(u > 0 and number(v["mm_per_px"]) > 0 and r.tags["power"], "缺量具或供电证据")
    require([f["s"] for f in v["frames"]] == list(TIMES), "缺测高时点")
    rows = []
    for frame in v["frames"]:
        s = frame["s"]
        row = dict(pose=r.tags["pose"], s=s, uncertainty_mm=u, image=frame["image"])
        require(row["image"] and row["pose"], "缺帧或姿态")
        for source in SOURCES:
            key = source+"_mm"
            row[key] = number(frame[key])
            row["delta_"+key] = row[key] - (rows[0][key] if rows else row[key])
        require(row["ruler_mm"] > u and row["firmware_mm"] >= FLOOR_MM, "无法证明净空")
        for j in AXES:
            values = [e["p"] for e in r.reads if e["axis"] == j and e["sample_s"] == s]
            require(len(values) == 3 and max(values)-min(values) <= SPAN_P, "肩肘腕三读不稳或缺失")
            key = f"axis{j}_p"
            row[key] = median(values)
            row["delta_"+key] = row[key] - (rows[0][key] if rows else row[key])
        row["resolved"] = abs(row["delta_ruler_mm"]) > 2*u
        rows.append(row)
    return rows


def evaluate(rows):
    final = [r for r in rows if r["s"] == TIMES[-1]]
    require(len(final) in POSES and len({r["pose"] for r in final}) == len(final), "姿态数不足、超额或重复")
    return True, (f"{len(final)} 个姿态，{TIMES[-1]} s 实物高度变化 mm "
                  f"{describe([r['delta_ruler_mm'] for r in final])}，"
                  f"超出两次读数合计不确定度 {sum(r['resolved'] for r in final)} 个姿态")


def draw(base, rows):
    dest = base / "figures"
    dest.mkdir(exist_ok=True)
    ids = sorted({r["run_id"] for r in rows})
    scale = max([1]+[abs(r["delta_ruler_mm"]) for r in rows])
    height = 300 + len(ids)*20
    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" width="720" height="{height}">',
           '<rect width="100%" height="100%" fill="white"/>',
           '<text x="20" y="22">侧视标尺相对变化 (mm)</text>',
           '<path d="M80 40V240M80 140H680" stroke="black" fill="none"/>']
    for y, v in [(40, scale), (140, 0), (240, -scale)]:
        svg.append(f'<text x="10" y="{y}">{v:.2f}</text>')
    for s in TIMES:
        svg.append(f'<text x="{75+20*s}" y="265">{s}s</text>')
    for i, key in enumerate(ids):
        color = f"hsl({i*137%360},65%,35%)"
        points = " ".join(f"{80+20*r['s']},{140-100*r['delta_ruler_mm']/scale:.2f}"
                          for r in rows if r["run_id"] == key)
        svg.append(f'<polyline points="{points}" stroke="{color}" stroke-width="2" fill="none"/>')
        svg.append(f'<text x="80" y="{290+20*i}" fill="{color}">{escape(key)}</text>')
    (dest/"E4_height.svg").write_text("\n".join(svg+["</svg>"]), encoding="utf8", newline="\n")


def run(base=BASE, *, out=None):
    return analyze("E4", "E4_height", measure, evaluate, base, draw, out=out)


if __name__ == "__main__":
    print(run()[1])
