"""六轮原始主机时间，限定同轴下一条命令之前。"""
import csv
import json
import sys
from pathlib import Path
from statistics import median
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from axis_calib import from_medians, inverse
from teach_motion import plan

BASE = ROOT / 'experiments'
TABLE = BASE / 'tables'


def response(run_id, trace, initial):
    commands = [(t, p, d) for t, kind, j, p, d in trace if j == 2 and kind == 'target']
    reads = [(t, p) for t, kind, j, p, _ in trace if j == 2 and kind == 'read' and p is not None]
    previous = initial
    for i, (t, p, duration) in enumerate(commands):
        drop, previous = previous-p, p
        if drop < 5:
            continue
        end = commands[i+1][0] if i+1 < len(commands) else float('inf')
        end = min(end, t+duration)
        window = [(at-t, v) for at, v in reads if t <= at < end]
        first, value = window[0] if window else (None, None)
        hit = next((ms for ms, v in window if value-v >= 5), None)
        yield dict(run_id=run_id, sent_ms=t, target=p, duration_ms=duration, step=drop,
                   speed=round(1000*drop/duration, 3), first_ms=first, first_p=value,
                   drop5_ms=hit, censored=hit is None)


def write_table(name, rows):
    TABLE.mkdir(exist_ok=True)
    with (TABLE/name).open('w', encoding='utf-8', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator='\n')
        w.writeheader()
        w.writerows(rows)


def load():
    for path in sorted((BASE/'E0').glob('*/meta.json')):
        info = json.loads(path.read_text(encoding='utf8'))
        data = json.loads(path.with_name('summary.json').read_text(encoding='utf8'))
        events = []
        for name, kind in [('commands', 'target'), ('trace', 'read')]:
            for line in path.with_name(name+'.jsonl').read_text(encoding='utf8').splitlines():
                r = json.loads(line)
                events.append((r['seq'], [r['t_ms'], kind, r['axis'], r['p'], r.get('duration_ms')]))
        yield info['run_id'], [row for _, row in sorted(events)], data['original']


def report(runs):
    fixture = json.loads((ROOT/'servo_fixture99.json').read_text(encoding='utf8'))['points']
    old = list(csv.reader((BASE/'firmware002/换段响应.csv').read_text(encoding='utf-8-sig').splitlines()))[1:]
    rows, endpoints, subset = [], [], []
    for run_id, trace, summary in runs:
        events = list(response(run_id, trace, fixture[0][1][2]))
        rows.extend(events)
        for row in events:
            key = summary['mode']+str(summary['offset'])
            match = next((r for r in old if r[0] == key and int(r[1]) == row['sent_ms']
                          and int(r[6]) == row['first_ms'] and int(r[7]) == row['first_p']), None)
            if match:
                if (int(match[8]) if match[8] else None) != row['drop5_ms']:
                    raise ValueError(f'下降时间不匹配 {row}')
                old.remove(match)
                subset.append(row)
        final = [r[3] for r in trace if r[1]=='target' and r[2]==2][-1]
        endpoints.append(dict(run_id=run_id, group=summary['mode'], offset=summary['offset'],
                              command=final, measured=fixture[-1][1][2]+summary['errors'][2],
                              error=summary['errors'][2], stall_ms=summary['stall_ms']))
    if old or len(endpoints) != 6:
        raise ValueError(f'原始记录不完整或 CSV 口径不一致：{old[:2]}')
    write_table('response.csv', rows)
    write_table('endpoints.csv', endpoints)
    valid = [r for r in subset if not r['censored']]
    def vals(field, items=valid):
        return [r[field] for r in items]
    def corr(field):
        return np.corrcoef(vals(field), vals('drop5_ms'))[0, 1]
    slow = [r for r in valid if r['speed'] < 70]
    fast = [r for r in valid if r['speed'] >= 70]
    ids = '、'.join(r['run_id'] for r in endpoints)
    result = f"""# 002 换段响应

由 experiments/analysis/response.py 从 E0 生成。run_id 为 {ids}。逐事件见 [response.csv](../../experiments/tables/response.csv)，终点见 [endpoints.csv](../../experiments/tables/endpoints.csv)。

## 观测口径

以 PC 发令时间为零点，不知道舵机实际收帧时刻。以同轴发令后首个有效回读为基线，在本段 T 到期或下一条 002 指令之前（取较早者）首次下降至少 5 P 记为命中。漏读不插值，未命中右删失。首读可能已经运动，采样和串口延时都包含在内。指令速度取相邻目标差绝对值除以 T。

按目标下降至少 5 P 共 {len(rows)} 条。与 Astra 换段响应.csv 按组、发令、首读时刻与读数逐行对齐 {len(subset)} 条，其中命中 {len(valid)} 条，删失 {len(subset)-len(valid)} 条。以下统计沿用原表子集，不把短段未命中计作零。

首读距发令 {min(vals('first_ms',subset))}–{max(vals('first_ms',subset))} ms。交接中的 38–97 ms 指疑停首个观测点，不能代替下降阈值。命中时间中位 {median(vals('drop5_ms')):g} ms，范围 {min(vals('drop5_ms'))}–{max(vals('drop5_ms'))} ms。与速度、步长的 Pearson r 分别为 {corr('speed'):.3f}、{corr('step'):.3f}。探索性按 70 P/s 分组，较慢组 n={len(slow)}，中位 {median(vals('drop5_ms',slow)):g} ms，较快组 n={len(fast)}，中位 {median(vals('drop5_ms',fast)):g} ms。

同一录制内重复观测，速度、步长、姿态及可观察时长混杂，不能作独立样本或认定因果。E2 固定步长、方向、姿态与空载，交错改变 T，另记首次有效回读、5 P、停稳和超时。判断较慢指令是否延长响应，再决定 E5。

"""
    # 末次只有 +1 P 微调。方向按前一主行程归类，仅作诊断，绝不导出实机配置。
    pairs = [(r['command'], r['measured']) for r in endpoints]
    def curve(rows):
        data = {}
        for x,y in rows:
            data.setdefault(x, []).append(y)
        return from_medians({(2,-1): data})
    curves = curve(pairs)
    held_out = []
    for i, (x,y) in enumerate(pairs):
        tr = curve(pairs[:i]+pairs[i+1:])[2,-1]
        if tr[0][0] <= x <= tr[-1][0]:
            estimate = np.interp(x, *zip(*tr))
            held_out.append(dict(run_id=endpoints[i]['run_id'], actual=y, predicted=estimate,
                                 error=round(estimate-y,3)))
    write_table('holdout.csv', held_out)
    # 换一条完全不同的短录制，在有数据的区间内只做软件回放。
    demo = [[0,[1500,1500,1800,1500,1500,1500]], [400,[1500,1500,1707,1500,1500,1500]]]
    demo_p = plan(demo, 1, calibration=curves)[-1][1][2]
    target = fixture[-1][1][2]
    assert inverse(curves, 2, target, target+1) is None
    a, b = np.polyfit(*zip(*pairs),1)
    result += f"""## 稳态数据的界限

最后一条指令只比前一目标高 1 P，混有下行主行程与微小反向。用历史摘要终差加示教终点还原每轮实测中位，A 无三读原件。按同一指令的组间中位形成探索曲线 {curves[2,-1]}，不能辨识双向回差。002 目标 {target} P 超出实测包络，通用反解拒绝外推。线性回归外推对应约 {(target-b)/a:.1f} P，只是数学估计，禁止下发。没有证据显示 +17 P 已改善。

逐轮留一，用其余数据预测同指令的回读，覆盖 {len(held_out)} 轮，平均绝对误差 {np.mean([abs(r["error"]) for r in held_out]):.2f} P，见 [留出表](../../experiments/tables/holdout.csv)。另造两点下降录制，目标 1707 P 在包络内，反解 {demo_p} P。均为离线检查，不能证明实机纠偏效果。

其他轴末次指令范围不足以识别两条曲线。E1 要补全双向区间，再做独立留出轨迹 E3。不同轨迹的合成可逆模型测试仅验证软件。
"""
    (ROOT/'docs/reviews/002_换段响应.md').write_text(result, encoding='utf8', newline='\n')


if __name__ == '__main__':
    report(load())
