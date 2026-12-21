"""从原件重算论文素材表。退出 0 一致，1 不一致，2 参数/输出错误，3 仅缺证据。"""
import argparse
from pathlib import Path
import re
import subprocess
import sys

import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tools import analyze_probe as probe, analyze_stream_trace as stream
from tools.offline_report import ROOT, read_json, save
from experiments.analysis.common import require

BASE = "ad418f47bfd68c033e481432acaea35ee3ebae82"
PROTECTED = ("teach_recording.json", "experiments/E0", "firmware/hex", "firmware/app",
             "experiments/firmware002", "firmware/exp_candidate/jibot_flow.c")
OK, BAD, MISSING = "一致", "不一致", "原始证据缺失"


def repository(root):
    def git(*args):
        return subprocess.check_output(["git", "-C", str(root), *args], encoding="utf8").splitlines()
    tracked = set(git("ls-files", "--", "logs")) - {"logs/.gitkeep"}
    paths = (*PROTECTED, "logs")
    changed = set(git("diff", "--name-only", BASE, "--", *paths))
    changed.update(git("diff", "--cached", "--name-only", BASE, "--", *paths))
    changed.update(git("ls-files", "--others", "--", *PROTECTED))
    changed.update(git("diff", "--name-only", BASE, "HEAD", "--", *paths))
    require(not tracked and not changed, f"跟踪日志 {sorted(tracked)}，保护路径变化 {sorted(changed)}")
    return [git("rev-parse", "HEAD")[0]]


def numbers(s):
    return [float(x) for x in re.findall(r"[-+]?\d+(?:\.\d+)?", s.replace("−", "-"))]


def quantiles(xs):
    return np.percentile(xs, [50, 25, 75]).tolist()


def e1(folder, key):
    rows = probe.from_runs(folder)
    if not rows:
        raise FileNotFoundError(str(folder))
    _, table, _, _ = probe.summarize(rows)
    require(list(table["axes"]) == [key] and not table["source"]["synthetic"], "轴或来源异常")
    grid = table["axes"][key]["targets"]
    return [grid[0], grid[-1], grid[1]-grid[0],
            *quantiles([r["bias_p"] for r in rows if r["direction"] == -1]),
            *quantiles([r["bias_p"] for r in rows if r["direction"] == 1]),
            *quantiles([r["backlash_p"] for r in rows if r["direction"] == r["sweep"] == 1]),
            max(r["repeat_p"] for r in rows)]


def short(logs, group):
    nominal = read_json(logs/"short_route_feedforward.json")["points"][-1][1]
    runs = [stream.analyze(read_json(logs/f"short_ff_{group}_{i}.json"), nominal) for i in (1, 2)]
    require(all(r["completed"] for r in runs), "短路线不完整")
    axes = ("001", "002")
    return [*[r["stages"][0][k]["residual"] for k in axes for r in runs],
            *[r["fix_rounds"] for r in runs],
            *[r["axes"][k]["residual"] for r in runs for k in axes]]


def paired(logs, batch):
    nominal = read_json(logs/"e3_route_full_coverage.json")["points"][-1][1]
    runs = []
    for path, meta in stream.inputs([], logs/f"e3_{batch}_index.json"):
        require(path.parent == logs.resolve(), "清单越界")
        runs.append(stream.analyze(read_json(path), nominal, name=path.name, meta=meta))
    result = stream.summarize(runs)
    require(not result["unpaired"] and result["pairs"] == list(map(str, range(1, 11))), "配对不完整")
    for key in ("001", "002"):
        axis = result["axes"][key]
        stats = axis["stats"]
        yield [*[v for g in stream.GROUPS for v in quantiles(
            [r["axes"][key]["residual"] for r in runs if r["group"] == g])],
            *axis["absolute"], stats["median"], *stats["ci95"],
            float(format(stats["p"], ".3g")), stats["nonzero"]]


def verify(root, logs):
    doc = (root/"docs/reviews/论文实验素材_E1_E3.md").read_text("utf-8")
    table = [line.strip("|").split("|") for line in doc.splitlines() if line.startswith("|")]
    checks = []

    def row(label, width):
        matches = [r for r in table if r[0].strip() == label]
        require(len(matches) == 1 and len(matches[0]) == width, f"表行缺失、重复或列数错误 {label}")
        return matches[0]

    def check(name, calculate, expected=None):
        item = dict(name=name)
        checks.append(item)
        try:
            if expected:
                item["document"] = expected()
            item["actual"] = calculate()
            item["status"] = OK if not expected or item["actual"] == item["document"] else BAD
        except FileNotFoundError as exc:
            item.update(status=MISSING if expected else BAD, reason=str(exc))
        except (ValueError, TypeError, KeyError, IndexError, OSError, subprocess.CalledProcessError) as exc:
            item.update(status=BAD, reason=str(exc))

    check("Git", lambda: repository(root))
    for key in ("000", "001", "002", "004"):
        batch = "002_batch2" if key == "002" else key
        label = "002 第二批" if key == "002" else key
        def expected_e1():
            cells = row(label, 8)
            return numbers(" ".join([cells[1], *cells[4:]]))
        check("E1 "+key, lambda: e1(logs/f"e1_{batch}_runs", key), expected_e1)
    for label, group in (("默认", "default"), ("前馈", "bias")):
        def expected_short():
            _, a, b, fix, end = row(label, 5)
            count = [0] if fix == "均无" else numbers(fix)
            return numbers(a)+numbers(b)+count*2+numbers(end)*(2 if "两次均" in end else 1)
        check("短路线 "+label, lambda: short(logs, group), expected_short)
    for label, batch in (("全量反解", "full"), ("门控", "gate")):
        check("E3 "+label, lambda: list(paired(logs, batch)),
              lambda: [numbers(" ".join(row(label+" "+k, 6)[1:])) for k in ("001", "002")])
    states = {c["status"] for c in checks}
    return dict(checks=checks, exit=1 if BAD in states else 3 if MISSING in states else 0)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--logs", type=Path, default=ROOT/"logs")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args(argv)
    try:
        result = verify(ROOT, args.logs)
        report = "# 论文素材表复核\n\n" + "".join(
            f"- {c['name']} {c['status']} {c.get('reason', '')}\n"
            f"  - 文档 {c.get('document', '—')}，复算 {c.get('actual', '—')}\n"
            for c in result["checks"])
        if args.out:
            save(args.out, result, report)
        print(report)
        return result["exit"]
    except (OSError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    raise SystemExit(main())
