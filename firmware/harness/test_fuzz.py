"""固定种子合成节点，MinGW 虚拟总线，不加载真实串口。"""
from binascii import crc_hqx
from collections import Counter
import json
import random
import re
import unittest

from firmware.harness.compare import APP, ROOT, board, compile_sim

SEED = 20261220
COUNT = 128


def generate(seed):
    rng = random.Random(seed)
    points = [[0, [1500]*6]]
    sign = rng.choice((-1, 1))
    multi = rng.choice((True, False))
    steps = [1, 1, 0, -1, -1, 1] + rng.choices((-1, 0, 1), k=rng.randint(1, 6))
    for index, step in enumerate(steps):
        t, pose = points[-1]
        q = pose.copy()
        q[2] += sign*step*rng.randint(1, 9 if index < 6 else 36)
        if multi:
            for axis in (1, 3, 4):
                q[axis] += rng.randint(-24, 24)
        points.append([t+rng.randint(120, 450), q])
    return dict(points=points, multi=multi, late=rng.randint(0, 40),
                knot=rng.choice((0, 3, 5)), period=rng.randint(70, 260),
                contact=rng.randint(1, 260), fault=rng.choice(("急停", "打断", "租约", "装载",
                                                             "CRC", "序号", "摘要")))


def check_packets(sim, merge, case):
    frames = [frame for frame, _ in board.packets(case["points"])]
    digest = 0xffff
    for seq, frame in enumerate(frames[1:-1]):
        assert re.fullmatch(rb"\$IPD[0-9]{31}\*[0-9A-F]{4}!", frame)
        assert int(frame[4:7]) == seq and crc_hqx(frame[:-6], 0xffff) == int(frame[-5:-1], 16)
        digest = crc_hqx(frame[4:-6], digest)
    assert int(frames[-1][4:8], 16) == digest
    fault = case["fault"]
    sim.dll.reset_fake()
    assert sim.send(frames[0]) == b"@IPB!"
    if fault == "装载":
        sim.dll.tick(1199)
        assert sim.dll.Flow_Active()
        sim.dll.tick(1200)
    elif fault in ("CRC", "序号", "摘要"):
        if fault == "CRC":
            bad = frames[1][:-5] + f"{int(frames[1][-5:-1], 16)^1:04X}!".encode()
        elif fault == "序号":
            bad = frames[2]
        else:
            for i, frame in enumerate(frames[1:-1]):
                assert sim.send(frame) == f"@IPD{i:03d}!".encode()
            bad = board._checked((b"$IPE" if merge else b"$IPG") + f"{digest^1:04X}".encode())
        assert sim.send(bad) == b"@IPERR!"
    else:
        sim.start(case["points"], merge)
        contact = case["contact"]
        for t in range(contact+1):
            sim.dll.tick(t)
        assert re.fullmatch(rb"@IPR:[0-9]{24}!", sim.send(b"$IPQ!"))
        if fault == "租约":
            for t in range(contact+1, contact+350):
                sim.dll.tick(t)
            assert sim.dll.Flow_Active()
            before = sim.val("n")
            sim.dll.tick(contact+350)
        else:
            before = sim.val("n")
            sim.send(b"$DST!" if fault == "急停" else b"$OTHER!")
        assert sim.val("stopped") == 1 and sim.val("n") == before
    assert not sim.dll.Flow_Active()
    count = sim.val("n")
    if fault in ("装载", "CRC", "序号", "摘要"):
        assert count == 0
    sim.dll.tick(5000)
    assert sim.val("n") == count


def check_path(points, events):
    end = points[0][1].copy()
    for ms, axis, pulse, duration in events:
        assert 0 <= axis < 6 and 500 <= pulse <= 2500 and 0 < duration <= 9999
        i = next(i for i, (t, _) in enumerate(points) if t > ms)
        start, stop = points[i-1][1][axis], points[i][1][axis]
        direction = stop-start
        assert direction
        if ms+duration > points[i][0]:
            assert axis == 2 and ms == points[i-1][0]
            while points[i][0] < ms+duration:
                i += 1
                new = points[i][1][axis]
                assert (new-stop)*direction > 0, "合并跨过停留或换向"
                stop = new
            assert points[i][0] == ms+duration and pulse == stop
        assert min(start, stop) <= pulse <= max(start, stop)
        if ms+duration == points[i][0]:
            assert pulse == stop
        end[axis] = pulse
    assert end == points[-1][1]


def delayed(sim, merge, case, nominal):
    points, late = case["points"], case["late"]
    # 首节点、停留后的第一段、反向段均为新斜坡。E 顺延共用时钟，G 保留原时钟。
    at = points[case["knot"]][0]
    finish = points[-1][0] + (late if merge else 0)
    sim.start(points, merge)
    for t in range(finish+1):
        if at <= t < at+late:
            continue
        sim.dll.tick(t)
        if t == at+late and late > 20:
            assert not sim.dll.Flow_Active() and sim.val("stopped") == 1
            sim.dll.tick(finish+500)
            assert sim.events().tolist() == [r for r in nominal if r[0] < at], "迟到后补发"
            return
        if t < finish and t % case["period"] == 0:
            assert re.fullmatch(rb"@IPR:[0-9]{24}!", sim.send(b"$IPQ!"))
        if t == finish-1:
            assert sim.dll.Flow_Active(), "提前结束"
    assert sim.send(b"$IPQ!") == b"@IPDONE!" and not sim.val("stopped")
    expected = []
    for ms, axis, p, dt in nominal:
        if merge and ms >= at:
            ms += late
        elif not merge and ms == at:
            ms += late
            dt -= late
        expected.append([ms, axis, p, dt])
    sim.dll.tick(finish+500)
    assert sim.events().tolist() == expected, "事件数量、时刻、目标或时长异常"


class Fuzz(unittest.TestCase):
    def test_virtual_bus(self):
        if not __debug__:
            self.fail("虚拟总线验证禁止使用 -O")
        ip2 = compile_sim("fuzz_ip2", APP/"jibot_flow.c")
        candidate = compile_sim("fuzz_candidate", ROOT/"firmware/exp_candidate/jibot_flow.c")
        failures, counts = [], Counter()
        for seed in range(SEED, SEED+COUNT):
            case = generate(seed)
            counts[case["fault"]] += 1
            counts["多轴" if case["multi"] else "仅肘"] += 1
            counts["超时" if case["late"] > 20 else "限内"] += 1
            try:
                events = []
                counts_002 = []
                for sim, merge in ((ip2, False), (candidate, True)):
                    nominal = sim.play(case["points"], merge)[0].tolist()
                    check_path(case["points"], nominal)
                    delayed(sim, merge, case, nominal)
                    check_packets(sim, merge, case)
                    counts_002.append(sum(r[1] == 2 for r in nominal))
                    events.append([r for r in nominal if r[1] != 2])
                assert counts_002[1] <= counts_002[0], "肘轴额外发帧"
                assert events[0] == events[1], "其他轴时序变化"
            except Exception as exc:
                import traceback
                failures.append(dict(seed=seed, case=case, mode="E" if merge else "G",
                                     error=repr(exc), detail=traceback.format_exc()))
        print(f"种子 {SEED} 起，{COUNT} 条合成轨迹，失败 {len(failures)} 条，"
              + ("未通过" if failures else "通过") + "。"
              + "、".join(f"{name} {n}" for name, n in sorted(counts.items())))
        if failures:
            self.fail(json.dumps(failures, ensure_ascii=False))


if __name__ == "__main__":
    unittest.main()
