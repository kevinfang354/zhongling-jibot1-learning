"""离线清单，不打开设备，不含发令逻辑。"""
import argparse
from hashlib import sha256
import json
import random
import re
import subprocess

from .analysis import e1, e2, e3
from .analysis.common import SEED, pulse, require, BASE
from jibot.config import RATE, ACCEL

AXES = (2, 1, 3, 5, 0, 4)


def head():
    return subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=BASE, text=True).strip()


def probes(safe=None, count=9):
    require(isinstance(safe, dict) and safe and set(safe) <= set(map(str, AXES)),
            "必须按轴提供已核定的安全区与两个外侧进入点")
    require(type(count) is int and count in e1.GRID, "每遍须 9–11 点")
    for axis in AXES:
        if str(axis) not in safe:
            continue
        limits = safe[str(axis)]
        require(isinstance(limits, list) and len(limits) == 4, "须提供低侧进入点、网格两端、高侧进入点")
        low, a, b, high = map(pulse, limits)
        require(low < a < b < high and b-a >= count-1, "进入余量不足或网格重复")
        grid = [a+round(i*(b-a)/(count-1)) for i in range(count)]
        for sweep in e1.SWEEPS:
            for sign in (1, -1):
                previous = low if sign == 1 else high
                for i, target in enumerate(grid[::sign]):
                    yield dict(axis=axis, direction=sign, sweep=sweep, target_p=target,
                               required_start_p=previous, outside_entry=i == 0)
                    previous = target


def blocks(groups, repeats):
    rng = random.Random(SEED)
    last = None
    for pair in range(1, repeats+1):
        order = list(groups)
        rng.shuffle(order)
        if order[0] == last:
            order[0], order[1] = order[1], order[0]
        for item in order:
            yield pair, item
        last = order[-1]


def delays(start_p=None, step_p=None):
    pulse(start_p)
    shortest = min(e2.DURATIONS)/1000
    require(type(step_p) is int and e2.DROP_P < step_p <= min(
        RATE[2]*shortest, ACCEL[2]*shortest**2/2), "下行步长不满足最短 T 的 RATE/ACCEL 或下降判据")
    target = pulse(start_p-step_p)
    for block, duration in blocks(e2.DURATIONS, e2.PER_DURATION):
        yield dict(axis=2, block=block, required_start_p=start_p, target_p=target, duration_ms=duration)


def ablation():
    for pair, group in blocks(e3.GROUPS, e3.N):
        yield dict(pair=pair, group=group)


GENERATORS = dict(E1=probes, E2=delays, E3=ablation)


def encode(data):
    return json.dumps(data, sort_keys=True, ensure_ascii=False, separators=(",", ":"), allow_nan=False)


def generate(experiment, params, commit=None):
    commit = head() if commit is None else commit
    require(re.fullmatch("[a-f0-9]{40}", commit), "提交号无效")
    require(experiment in GENERATORS and isinstance(params, dict), "实验或参数错误")
    if experiment == "E1":
        params = {"count": 9, **params}
    rows = [dict(order=i, **row) for i, row in enumerate(GENERATORS[experiment](**params), 1)]
    manifest = dict(experiment=experiment, params=params, commit=commit,
                    seed=None if experiment == "E1" else SEED)
    result = dict(manifest=manifest, rows=rows)
    manifest["sha256"] = sha256(encode(result).encode()).hexdigest()
    return result


def verify(plan, commit):
    m = plan["manifest"]
    expected = generate(m["experiment"], m["params"], commit)
    require(encode(plan) == encode(expected), "计划内容、摘要或当前提交不匹配")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="只生成预注册数据，不发送命令")
    parser.add_argument("experiment", choices=GENERATORS)
    parser.add_argument("--params", default="{}", help="JSON 对象，E1 须提供核定 safe，E2 须提供 start_p、step_p")
    args = parser.parse_args()
    try:
        print(encode(generate(args.experiment, json.loads(args.params))))
    except (ValueError, TypeError, KeyError) as exc:
        parser.error(f"计划无效（{exc}）")
