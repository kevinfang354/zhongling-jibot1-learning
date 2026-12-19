"""Reproducible, hardware-free preflight. Prints cell estimates as CSV to stdout."""
import csv
import sys
from pathlib import Path
from types import SimpleNamespace

import jibot_lab
import route_template
from twin_vision import VisionStation, route_points


def main():
    station = VisionStation(Path(__file__).with_name("vision_routes.json"))
    if station.sparse.dimensions != [9, 12] or not station.sparse.confirmed_at:
        raise SystemExit("需要已保存的 9×12 四点标定。")
    board = SimpleNamespace(columns=9, rows=12)
    routes = {key: route_points(points) for key,points in station.saved.items() if key.startswith("9x12/")}
    writer = csv.writer(sys.stdout,lineterminator="\n")
    writer.writerow(["cell","template","model_before_mm","model_after_mm","pitch_delta_deg",
                     "pregrasp_dz_mm","excluded"])
    passed = 0
    for row in range(3,7):
        for column in "CDEFG":
            cell = column+str(row)
            try:
                plan = route_template.choose_plan(routes,board,station.sparse,cell,
                                                  route_template._cell_grid(cell))
            except ValueError as exc:
                writer.writerow([cell,"","","","","",str(exc)])
            else:
                passed += 1
                writer.writerow([cell,plan["template_cell"],plan["raw_error_mm"],plan["terminal_mm"],
                                 plan["terminal_deg"],plan["vertical_mm"]," / ".join(plan["excluded"])])
    print(f"通过模型检查 {passed}/20 格。未采集实机数据，不能当作抓取成功率。",file=sys.stderr)


if __name__=="__main__":
    main()

