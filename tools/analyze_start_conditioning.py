"""R18 固定批次离线复核。只读原始归档，不导入采集脚本。"""
import argparse
from collections import Counter
import csv
from datetime import datetime
import hashlib
import json
from pathlib import Path
import random
import re
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import axis_bias
import hold_guard
from experiments.analysis.common import pulse, require
from tools import analyze_arm_ablation as old
from tools.offline_report import read_json, save

START = [1329, 1959, 2007, 656, 1425, 1413]
GROUP = {"F": "full", "E": "elbow"}
STAMP = datetime.fromisoformat


def lines(path):
    return [json.loads(s, object_pairs_hook=axis_bias.unique)
            for s in path.read_text("utf-8-sig").splitlines()]


def schedule():
    rng = random.Random(20261222)
    rows = []
    for block in range(1, 7):
        orders = ["FE", "EF"] * 2
        rng.shuffle(orders)
        for j, order in enumerate(orders, 1):
            pair = (block-1)*4+j
            for pos, letter in enumerate(order, 1):
                seq, g = len(rows)+1, GROUP[letter]
                rows.append(dict(seq=seq, pair=pair, pos_in_pair=pos, block=block, block_pos=j,
                                 order=order, group=g, letter=letter, params_file=f"params_{g}.json",
                                 file=f"run_{seq:02}_{g}_p{pair:02}.json"))
    return rows


def plans(d, b):
    manifest = read_json(d/"manifest.json")
    route, table = d/"e3_route_full_coverage.json", d/"combined_bias_table_all.json"
    for key, file in [("route", route), ("combined_table", table), ("bias_002", d/"bias_002.json"),
                      ("params_full", d/"params_full.json"), ("params_elbow", d/"params_elbow.json")]:
        require(hashlib.sha256(file.read_bytes()).hexdigest() == manifest[key+"_sha256"], key+" 哈希冲突")
    require(read_json(d/"bias_002.json")["axes"] == {"002": read_json(table)["axes"]["002"]}, "肘轴表")
    require(len(old.read_recording(route)["points"]) == 145, "路线长度")
    ref, plan = read_json(b/"plan_check.json"), read_json(d/"plan_check.json")
    require(ref["start"] == ref["nominal"] == plan["start"] == plan["nominal"] == START, "名义起终点")
    events = old.rebuild(b, ref, route, table)
    lives = {}
    for g in GROUP.values():
        param = read_json(d/f"params_{g}.json")
        check = plan["checks"][g]
        require(check["params_file"] == f"params_{g}.json" and
                check["sha256"] == manifest[f"params_{g}_sha256"], "参数指纹冲突")
        for axis in (1,2):
            require(check[f"axis{axis}"] == [[t,p] for t,frames in events[g]
                    for a,p,_ in frames if a == axis], "逐轴计划冲突")
        require(param == dict(bias_gate_p=12, bias_table=table.name if g == "full" else "bias_002.json"),
                "参数来源")
        live = read_json(d/f"live_smooth_{g}.json")
        info = lives[g] = live["live"]
        require(live["ok"] and info["ok"] and info["tier"] == "standard"
                and info["events"] == 19 and info["duration_ms"] == 6286, "实时计划")
        for k in ("commands", "duration_ms", "events", "chunks", "bias_compensation", "params"):
            require(info[k] == read_json(b/f"live_smooth_{g}.json")["live"][k], g+" "+k)
            if k != "params":
                require(info[k] == plan["checks"][g][k], "计划摘要 "+k)
    expected = schedule()
    require(read_json(d/"run_plan.json") == expected and plan["blocks"] ==
            [[r["order"] for r in expected[i:i+8:2]] for i in range(0,48,8)], "计划与种子不符")
    return ref, events, lives


def pose(text):
    values = json.loads(text)
    require(len(values) == 6 and all(pulse(x) for x in values), "六轴姿态无效")
    return values


def stdout_rows(raw):
    try:
        text = raw.decode("utf-8-sig")
    except UnicodeDecodeError:
        text = raw.decode("gb18030")
    rows, pending = [], {}
    for line in text.splitlines():
        if line.startswith("PREP before"):
            require(not pending, "重复 before")
            m = re.match(r"PREP before pose (\[.*?\])", line)
            require(m, "before 格式")
            pending["before"] = pose(m[1])
        elif line.startswith("PREP pre-trigger"):
            require(list(pending) == ["before"], "缺 before 或重复 pre")
            m = re.fullmatch(r"PREP pre-trigger pose (\[.*?\]) residual001/002=([+-]\d+)/([+-]\d+) "
                             r".*?Z ([+-][\d.]+) mm stable=(True|False)", line)
            require(m, "pre-trigger 格式")
            pre = pose(m[1])
            meta = hold_guard.metrics(START, [pre])
            require(meta["dp"][:2] == [int(m[2]), int(m[3])] and f"{meta['dz']:+.1f}" == m[4], "PREP 矛盾")
            pending.update(pre=pre, stable=m[5] == "True")
        elif m := re.fullmatch(r"(\d+) p(\d+) (\w+)\s+(.*)", line):
            require("pre" in pending and int(m[1]) == len(rows)+1, "PREP 顺序")
            rows.append(dict(**pending, seq=int(m[1]), pair=int(m[2]), group=m[3], outcome=m[4]))
            pending = {}
    require(not pending, "孤立 PREP")
    return rows


def gate(meta, stable):
    if not stable:
        return "not_stable"
    if max(map(abs, meta["dp"][:2])) > 5:
        return "start_residual_out_of_+-5"
    if meta["reason"] or meta["span"] > .5 or max(map(abs, meta["dp"])) > 10:
        return "hold_guard:"+meta["reason"]
    return ""


def current_log(log, before, trigger):
    # 秒级滚动窗口。按本次准备时间裁去旧记录，首条可能已截断。
    current = [x for x in log if x["t"] >= before.strftime("%H:%M:%S")]
    marks = [i for i, x in enumerate(current) if "另计回起点" in x["text"]]
    require(len(marks) == 1 and current[marks[0]]["t"] >= trigger.strftime("%H:%M:%S"), "触发锚点")
    i = marks[0]
    moves = []
    for x in current[:i]:
        s = x["text"]
        m = re.match(r"(00[12]) (→ P|闭环校正|闭环到位|闭环结束)", s)
        if m:
            nums = list(map(int, re.findall(r"[+-]?\d+", s[4:])))
            moves.append(dict(time=x["t"], axis=m[1], kind=m[2], target=nums[0],
                              actual=None if m[2] == "→ P" else nums[1],
                              corrected=nums[2] if m[2] == "闭环校正" else None, text=s))
    return moves, current[i:]


def check_run(row, r, info, events):
    n = row["seq"]
    require(all(row[k] == r[k] for k in schedule()[0] if k not in ("pos_in_pair", "file"))
            and r["tier"] == "standard" and r["smooth_info"] == info, f"{n} 运行身份或计划")
    require(row["actual_start"] == r["trigger_time"] == r["time"]
            and STAMP(row["time"]) <= STAMP(r["time"]) < STAMP(row["actual_end"]), "触发时序")
    prep = r["prepare"]
    hist = prep["resets"]
    require(r["resets"] == hist and [x["phase"] for x in hist] == ["before", "after_reset", "pre_trigger"]
            and prep["residual_pre_trigger"] == r["start_pre_trigger"] == row["pre_trigger_residual"]
            and prep["reset_count"] == 1 and prep["gate_individual"] and prep["static_wait_ok"]
            and prep["reset_target"] == {"001": 1956, "002": 1999}
            and prep["reset_prep_pulse"] == {"001": 1934, "002": 1982}, "准备记录")
    for x in hist:
        require(x["pose"] == prep["pose_"+x["phase"]] and x["metrics"] == hold_guard.metrics(START, [x["pose"]]),
                "准备姿态或模型不符")
    t0, t1, t2 = [STAMP(x["time"]) for x in hist]
    require(t0 < t1 and (t2-t1).total_seconds() >= 9.95 and t2 <= STAMP(row["time"]), "静置时序")
    after = hist[1]["pose"]
    require(hist[0]["pose"] == row["before"] and hist[2]["pose"] == row["pre"]
            and hist[1]["metrics"] == prep["metrics_after_reset"]
            and hist[2]["metrics"] == prep["metrics_pre_trigger"]
            and prep["stable"] == row["stable"] == (max(abs(a-b) for a,b in zip(after, row["pre"])) <= 1),
            "准备与 stdout 冲突")
    moves, log = current_log(r["log"], t0, STAMP(r["time"]))
    raw = r["trace"]["samples"]
    row.update(after=after, after_meta=hist[1]["metrics"], reset_time=hist[0]["time"],
               wait_s=(t2-t1).total_seconds(), moves=moves, endpoint=r["endpoint"],
               targets=sum(s[1] == "target" for s in raw), reads=sum(s[1] == "endpoint" for s in raw))
    if row["status"] == "failed":
        stop = [x["text"] for x in log if x["text"].startswith("已停止复现")]
        require(r["bad"] and not raw and len(stop) == 1 and row["reason"] == "bad_reads", "中止证据")
        match = re.search(r"肩/肘/腕 ([+-]\d+)/([+-]\d+)/([+-]\d+)", stop[0])
        require(match, "缺中止俯仰读数")
        dp = list(map(int, match.groups()))
        meta = hold_guard.metrics(START, [[0]+[v+e for v,e in zip(START[1:4], dp)]])
        require(meta["reason"] and meta["text"] in stop[0], "保护原因")
        require(row["outcome"].startswith("first 001=None 002=None"), "中止 stdout 冲突")
        row.update(stop=stop[0], platform_meta=meta, clean=False)
        return
    parsed = old.stream.analyze({k:v for k,v in r.items() if k != "group"}, START)
    require(parsed["completed"] and parsed["within"] and parsed["three_reads"] and not parsed["fixes"]
            and not r.get("aborted_early") and not any("已停止复现" in x["text"] for x in log),
            f"{n} 轨迹异常 {parsed['issues']}")
    aligned = old.timing.align(r, events, row["file"])
    start, late, warnings = old.log_metrics(log)
    require(late == max(x["offset"] for x in aligned), "调度延迟")
    stage = parsed["stages"][0]
    end = [x["residual"] for x in stage.values()]
    spans = [x["span"] for x in stage.values()]
    label = f"001={end[1]} 002={end[2]}"
    require(row["outcome"] == f"first {label} final {label} fix=False spans={max(spans)} resets=1",
            "stdout 终差冲突")
    endpoint = "示教复现完成，实测减目标 P · "+" ".join(f"{i:03}={e:+d}" for i,e in enumerate(end))
    summary = r["summary"]
    require(max(spans) <= 3 and r["final_pulses"] == [x["median"] for x in stage.values()]
            and summary["residual_first"] == summary["residual_final"] == {str(i):v for i,v in enumerate(end)}
            and summary["endpoint_reads"] == row["reads"] == 18 and not summary["fix_triggered"]
            and summary["endpoint_spans"] == {str(i):v for i,v in enumerate(spans)}
            and r["endpoint"] == endpoint and not row["reason"], "终点冲突")
    guard = [x["text"] for x in log if x["text"].startswith("复现终点 · ")]
    meta = hold_guard.metrics(START, [[v+e for v,e in zip(START,start)]])
    row.update(start=start, platform_meta=meta, end=end, spans=spans, stage=stage, late_ms=late,
               endpoint_median_meta=hold_guard.metrics(START,[r["final_pulses"]]),
               short_ms=max([0]+[-x["margin"] for x in aligned if "margin" in x]),
               drift=[x-y for x,y in zip(start[1:3], row["pre_meta"]["dp"])],
               hold=guard, warnings=warnings, clean=not warnings and not meta["reason"])


def pair_rows(rows):
    require(len(rows)%2 == 0, "缺配对计划位")
    pairs = []
    for a,b in zip(rows[::2], rows[1::2]):
        require(a["pair"] == b["pair"] and a["order"] == b["order"] == a["letter"]+b["letter"]
                and (a["pos_in_pair"], b["pos_in_pair"]) == (1,2), "同对顺序异常")
        ok = a["status"] == b["status"] == "completed"
        p = dict(pair=a["pair"], order=a["order"], first=a["status"], second=b["status"],
                 readable=ok, eligible=False)
        if "pre" in a and "pre" in b:
            p["pre_gap"] = [abs(x-y) for x,y in zip(a["pre"][1:3], b["pre"][1:3])]
        if ok:
            f,e = (a,b) if a["group"] == "full" else (b,a)
            gap = [abs(x-y) for x,y in zip(f["start"][1:3], e["start"][1:3])]
            individual = all(max(map(abs, r["start"][1:3])) <= 5 for r in (a,b))
            same = a["reset_count"] == b["reset_count"]
            p.update(gap=gap, same_reset=same, individual=individual, clean=a["clean"] and b["clean"],
                     abs_diff=[abs(x)-abs(y) for x,y in zip(f["end"],e["end"])])
            p["eligible"] = p["clean"] and same and individual and max(gap) <= 1
        pairs.append(p)
    return pairs


def previous(b, ref, events):
    out = []
    for item in read_json(b/"run_plan.json"):
        n,g,i = item["seq"],item["group"],item["pair"]
        require(g in old.GROUPS and type(n) is int and type(i) is int, "上一批身份")
        name = f"run_{n:02}_{g}_p{i:02}.json"
        data = read_json(b/name)
        x = old.audit_run(data, name, START, START, ref["checks"][g], events[g])
        out.append({k:x[k] for k in ("seq","pair","group","time","start","end","resets","warnings")})
    require(len(out) == 30 and {x["seq"] for x in out} == set(range(1,31))
            and {(x["pair"],x["group"]) for x in out}
            == {(p,g) for p in range(1,11) for g in old.GROUPS}, "上一批清单")
    return sorted(out, key=lambda x: STAMP(x["time"]))


def analyze(d, b):
    ref, events, lives = plans(d,b)
    attempts = lines(d/"attempts.jsonl")
    stdout = stdout_rows((d/"stdout.log").read_bytes())
    require(len(attempts) == len(stdout) == 42 and attempts[-1]["status"] == "failed"
            and all(a["status"] != "failed" for a in attempts[:-1]), "尝试、PREP 或停止位置冲突")
    rows = schedule()
    expected, positions, writes = set(), [], []
    last = None
    for row in rows:
        n,g = row["seq"], row["group"]
        if n > len(attempts):
            row.update(status="unattempted")
            continue
        a, s = attempts[n-1], stdout[n-1]
        require(all(row[k] == a[k] for k in ("seq","pair","group","file","pos_in_pair","block","letter"))
                and all(row[k] == s[k] for k in ("seq","pair","group")) and a["reset_count"] == 1,
                f"{n} 尝试顺序或身份冲突")
        require(last is None or last < STAMP(a["time"]), "时间倒序")
        last = STAMP(a.get("actual_end", a["time"]))
        meta = hold_guard.metrics(START, [s["pre"]])
        reason = gate(meta, s["stable"])
        require(a["pre_trigger_residual"] == dict(zip(("001","002"),meta["dp"]))
                and a["status"] in ("completed","not_started","failed")
                and bool(reason) == (a["status"] == "not_started"), f"{n} 门判定冲突")
        row.update(a)
        row.update(s, before_meta=hold_guard.metrics(START,[s["before"]]), pre_meta=meta,
                   gate_reason=reason, stability_source="stdout")
        if reason:
            require(a["reason"] == reason and s["outcome"] == "NOT_STARTED "+reason
                    and "actual_start" not in a, "未启动矛盾")
            continue
        require(s["outcome"].startswith("first "), "stdout 结果缺失")
        expected.add(row["file"])
        r = read_json(d/row["file"])
        check_run(row, r, lives[g], events[g])
        row["stability_source"] = "after_reset+pre_trigger"
        for t,k,axis,p,ms in r["trace"]["samples"]:
            item = dict(seq=n,pair=row["pair"],group=g,elapsed_ms=t,axis=axis,pulse=p)
            if k == "target":
                writes.append(dict(**item, duration_ms=ms, source="host_write_after"))
            elif k == "read" and p is not None:
                positions.append(dict(**item, source="platform_readback"))
    files = {f.name for f in d.glob("run_*.json") if f.name != "run_plan.json"}
    require(files == expected, f"运行文件冲突 {files ^ expected}")
    require(positions == lines(d/"positions.jsonl") and writes == lines(d/"host_writes.jsonl"), "旁表冲突")
    pairs = pair_rows(rows)
    counts = dict(status=Counter(r["status"] for r in rows),
                  groups=Counter(r["group"]+"/"+r["status"] for r in rows),
                  reasons=Counter(r["group"]+"/"+r["reason"] for r in rows if r.get("reason")),
                  clean=sum(bool(r.get("clean")) for r in rows),
                  hold_missing=sum(r.get("hold") == [] for r in rows),
                  median_alerts=[r["seq"] for r in rows if r.get("endpoint_median_meta",{}).get("reason")],
                  warnings=[r["seq"] for r in rows if r.get("warnings")],
                  readable=[p["pair"] for p in pairs if p["readable"]],
                  eligible=[p["pair"] for p in pairs if p["eligible"]],
                  host_writes=len(writes), positions=len(positions))
    return dict(counts=counts, rows=rows, pairs=pairs, prior=previous(b,ref,events))


def export_csv(path, rows):
    with path.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for row in rows for k in row)))
        w.writeheader()
        for row in rows:
            w.writerow({k:json.dumps(v,ensure_ascii=False) if isinstance(v,(dict,list)) else v
                        for k,v in row.items()})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("replication", type=Path)
    parser.add_argument("ablation", type=Path)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    result = analyze(args.replication, args.ablation)
    summary = json.dumps(result["counts"], ensure_ascii=False, indent=2)
    dest = save(args.out, result, "# R18 起点复核\n\n仅探索，缺独立测量。clean 指未见终点告警的完成位。"
                "空字段代表无记录。prior 单独计数。\n\n" + "~~~json\n"+summary+"\n~~~\n")
    for name in ("rows","pairs","prior"):
        export_csv(dest/(name+".csv"), result[name])
    print(summary)


if __name__ == "__main__":
    main()
