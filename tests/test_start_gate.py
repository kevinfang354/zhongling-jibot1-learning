"""Synthetic, in-memory R19 evidence. No hardware or local archives required."""
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
from dataclasses import FrozenInstanceError, replace
import json
import random
import unittest

import hold_guard
from jibot.protocol import AXIS_TOLERANCE
from tools import analyze_start_conditioning as sc
from tools import replay_start_gate as history
from tools import start_gate_protocol as sg


BATCH = sg.Batch("synthetic", "a"*64, "b"*64, "c"*64, 1)


def pose(x=0, y=0, z=0):
    p = list(sg.START)
    p[1:4] = [v+d for v,d in zip(p[1:4], (x,y,z))]
    return p


def stream(seq=1, offset=0, rev=0, final=None, rest=None, elbow=(2003,)):
    """One synthetic position. elbow contains actual readings, including corrections."""
    rows = []
    t = offset
    p = pose()

    def add(kind, dt, **fields):
        nonlocal t
        t += dt
        rows.append(dict(BATCH.identity(seq), kind=kind, ms=t, revision=rev+len(rows)+1,
                         pose=p.copy(), stamps=[t]*6, independent=p.copy(), sync_ms=t,
                         clearance_ok=True, path_ok=True, **fields))

    add("confirm", 10, confirmed=True, idle=True, previous=p.copy())
    for axis, target in sg.STEPS:
        command, duration = target, 800
        for i, actual in enumerate(elbow if target == 1999 else [target]):
            before = p.copy()
            p[axis] = actual
            err = target-actual
            add("step", duration+210, axis=axis, command=command, duration=duration,
                begin=t+10, before=before, direction=(actual > before[axis])-(actual < before[axis]),
                result="band" if abs(err) <= 4 else "limit" if i == 2 else "correct")
            command = target+max(-80, min(80, err))
            duration = max(180, min(600, 12*abs(err)))
    if rest is not None:
        p = rest
    add("rest", 100, reset_count=1, settled=True)
    for _ in range(100):
        add("sample", 100)
    add("return", 10, duration=1200)
    p = final or pose()
    add("start", 1550)
    add("start", 100)
    add("commit", 100, hold="pass", hold_ms=t+100)
    return rows


def next_stream(rows, **kwargs):
    last = rows[-1]
    return stream(last["seq"]+1, last["ms"], last["revision"], **kwargs)


def run(rows, gate=None):
    gate = gate or sg.Gate(BATCH)
    for e in rows:
        r = gate.feed(json.dumps(e))
        if r:
            return r
    return gate.finish()[rows[0]["seq"]-1]


def change(e, p):
    e.update(pose=p.copy(), independent=p.copy())


class GateTests(unittest.TestCase):
    def denied(self, rows, *reasons):
        gate = sg.Gate(BATCH)
        record = run(rows, gate)
        self.assertNotEqual(record.decision, "motion_allowed")
        self.assertIsNone(record.credential)
        self.assertTrue(set(reasons) <= set(record.reasons), record.reasons)
        self.assertFalse(any(r.decision == "motion_allowed" for r in gate.finish()))
        return record

    def test_frozen_reference_parity(self):
        self.assertEqual(list(sg.START), sc.START)
        self.assertEqual(sg.TOLERANCE, tuple(AXIS_TOLERANCE[i] for i in range(6)))
        for item in sc.schedule():
            for k,v in BATCH.identity(item["seq"]).items():
                if k in item:
                    self.assertEqual(item[k], v)
        rng = random.Random(20261221)
        for _ in range(200):
            p = pose(*(rng.randint(-18,18) for _ in range(3)))
            self.assertEqual(hold_guard.z(p), sg.height(p))
            self.assertEqual(bool(hold_guard.metrics(sc.START, [p])["reason"]),
                             "model_alert" in sg.window([p], "start"))

    def test_valid_ef_fe_credentials_immutable(self):
        gate = sg.Gate(BATCH)
        rows = stream()
        for i in range(1, 5):
            r = run(rows, gate)
            self.assertEqual(r.decision, "motion_allowed")
            self.assertEqual(r.identity["order"], "EF" if i < 3 else "FE")
            self.assertEqual(bool(r.credential), i%2 == 1)
            self.assertTrue(r.preparation_observed)
            if r.credential:
                self.assertEqual(r.credential.pose, sg.START)
                with self.assertRaises(FrozenInstanceError):
                    r.credential.seq = 9
            rows = next_stream(rows)
        records = gate.finish()
        self.assertEqual([r.seq for r in records], list(range(1,49)))
        self.assertEqual(records, sg.Gate.recover(BATCH, gate.journal))
        self.assertEqual(gate.finish(), records)
        with self.assertRaisesRegex(ValueError, "batch_closed"):
            gate.feed("{}")

    def test_individual_window(self):
        for i in (1,2):
            for d in (-6,-5,5,6):
                p = pose()
                p[i] += d
                for stage in ("rest","final"):
                    with self.subTest(axis=i, d=d, stage=stage):
                        r = run(stream(**{stage:p}))
                        self.assertEqual(r.decision == "motion_allowed", abs(d) == 5)
                        if abs(d) == 6:
                            self.assertIn(("rest" if stage == "rest" else "start")+"_window", r.reasons)

    def test_pair_each_axis_and_resets(self):
        for x,y in ((1,-1), (2,0), (0,-2), (-2,2)):
            gate = sg.Gate(BATCH)
            a = stream()
            run(a, gate)
            b = next_stream(a, final=pose(x,y))
            r = run(b, gate)
            self.assertEqual(r.decision == "motion_allowed", max(abs(x),abs(y)) <= 1)
            self.assertEqual(r.reasons, tuple(f"pair_gap_{i:03}" for i,v in enumerate((x,y),1)
                                              if abs(v) > 1))
        gate = sg.Gate(BATCH)
        run(a, gate)
        b[5]["reset_count"] = 2
        self.assertEqual(run(b, gate).reasons, ("reset_mismatch", "reset_budget"))
        a[5]["reset_count"] = 2
        self.denied(a, "reset_budget")

    def test_missing_first_no_preparation_or_repair(self):
        rows = stream()
        rows[0]["confirmed"] = False
        gate = sg.Gate(BATCH)
        self.assertFalse(run(rows, gate).preparation_observed)
        second = next_stream(rows[:1])
        r = run(second, gate)
        self.assertEqual(r.reasons, ("first_missing",))
        self.assertFalse(r.preparation_observed)
        third = next_stream(second[:1])
        self.assertEqual(run(third, gate).credential.seq, 3)

    def test_expiry_including_during_second(self):
        a = stream()
        for delay in (sg.TTL, sg.TTL-5000):
            gate = sg.Gate(BATCH)
            first = run(a, gate)
            b = stream(2, first.credential.issued_ms+delay-10, len(a))
            r = run(b, gate)
            self.assertEqual(r.reasons, ("first_expired",))
            self.assertEqual(r.preparation_observed, delay < sg.TTL)

    def test_identity_and_injected_credential(self):
        a = stream()
        for key, wrong in dict(batch_id="prior", seq=2, letter="F", group="full", order="FE",
                               pair=9, pos_in_pair=2, block=2, plan_hash="e"*64, params_hash="e"*64,
                               session_hash="e"*64, version=2).items():
            self.denied([dict(a[0], **{key:wrong})], "identity_"+key)
        self.denied([dict(a[0], first={})], "fields_confirm")
        for k in ("batch_id","plan_hash","params_hash","session_hash","version","order"):
            gate = sg.Gate(BATCH)
            run(a, gate)
            b = next_stream(a)
            b[-1][k] = 2 if k == "version" else "changed"
            self.assertEqual(run(b, gate).reasons, ("identity_"+k,))

    def test_invalid_batch_and_raw(self):
        for key,v in (("version", True), ("plan_hash", "x"*64), ("batch_id", ""), ("session_hash", 0)):
            with self.assertRaises(ValueError):
                replace(BATCH, **{key:v})
        for raw in ('{"kind":"confirm","kind":"step"}', '{"k":{"x":1,"x":2}}', '[]', '{', {}, None):
            gate = sg.Gate(BATCH)
            r = gate.feed(raw)
            self.assertEqual(r.decision, "insufficient_documentation")
            self.assertEqual(gate.finish(), sg.Gate.recover(BATCH, gate.journal))

    def test_frame_and_schema(self):
        first = stream()[0]
        for key in first:
            self.denied([{k:v for k,v in first.items() if k != key}])
        for change_ in (dict(seq=True), dict(seq=1.0), dict(confirmed=1), dict(idle=False),
                        dict(ms=-1), dict(revision=False), dict(pose=[1500]*5),
                        dict(pose=[True]*6), dict(pose=[2501]*6), dict(independent=[499]*6),
                        dict(independent=pose(0,2)), dict(stamps=[11]*6), dict(sync_ms=-1),
                        dict(kind="motion"), dict(previous=[None]*6), dict(path_ok=1)):
            self.denied([dict(first, **change_)])
        for key in ("path_ok", "clearance_ok"):
            r = self.denied([dict(first, **{key:False})], key+"_failed")
            self.assertEqual(r.decision, "aborted_protection")

    def test_loop_and_step_integrity(self):
        self.assertEqual(run(stream(elbow=(1994,2003))).decision, "motion_allowed")
        r = self.denied(stream(elbow=(1994,2009,2008)), "loop_limit")
        self.assertTrue(r.preparation_observed)
        for k,v,reason in (("result","pending","loop_pending"), ("result","overwritten","loop_overwritten"),
                           ("result","correct","loop_conflict"), ("direction",-1,"direction_anomaly"),
                           ("axis",1,"step_axis"), ("duration",801,"step_duration"),
                           ("command",2007,"step_command"), ("before",pose(),"step_before"),
                           ("begin",1,"step_begin")):
            a = stream()
            a[4][k] = v
            self.denied(a, reason)
        a = stream(elbow=(1994,2003))
        a[5]["command"] += 1
        self.denied(a, "step_command")

    def test_window_holes_endpoints_and_drift(self):
        a = stream()
        self.denied(a[:105]+[dict(a[106], revision=106)], "expected_sample")
        self.denied(a[:6]+[dict(a[7], revision=7)], "rest_gap")
        for i in (6, 55, 105):
            b = deepcopy(a)
            b[i]["pose"][5] += 2
            b[i]["independent"][5] += 2
            self.denied(b, "rest_unstable")
        a[105]["stamps"][2] -= 1
        self.denied(a, "rest_short")
        r = self.denied(stream(rest=pose(-1,2,-5), final=pose(-1,10,-5)), "model_alert","start_window")
        self.assertEqual(r.decision, "aborted_protection")
        self.assertEqual(r.reasons[0], "model_alert")

    def test_start_recheck_and_hold(self):
        for value in ("missing", "late", "alert", "pending"):
            a = stream()
            a[-1]["hold"] = value
            self.denied(a, "hold_"+(value if value != "pending" else "value"))
        for k,v,reason in (("hold_ms", 0, "hold_time"), ("sync_ms", 0, "sync_time"),
                           ("stamps", [0]*6,"stale_read"), ("independent",None,"independent_read")):
            a = stream()
            a[-1][k] = v
            self.denied(a, reason)
        a = stream()
        change(a[-1], pose(2))
        self.denied(a, "start_unstable")
        a = stream()
        a[-1]["ms"] += 1
        self.denied(a, "commit_delay")
        a = stream()
        a[-2]["ms"] = a[-3]["ms"]
        self.denied(a, "time_order")

    def test_interrupts_before_commit_freeze(self):
        a = stream()
        for kind in sg.INTERRUPTS:
            gate = sg.Gate(BATCH)
            r = run(a[:-1]+[dict(kind=kind)], gate)
            self.assertEqual(r.reasons, (kind,))
            self.assertEqual(r.decision, "not_started" if kind == "wait" else "aborted_protection")
            self.assertEqual(len(gate.records), 48)
            with self.assertRaises(ValueError):
                gate.feed(json.dumps(a[-1]))

    def test_concurrent_commit_and_crash_prefix(self):
        a = stream()
        gate = sg.Gate(BATCH)
        for e in a[:-1]:
            self.assertIsNone(gate.feed(json.dumps(e)))
        audit = sg.Gate.recover(BATCH, gate.journal)
        self.assertEqual(audit[0].reasons[0], "incomplete_commit")
        with ThreadPoolExecutor(2) as pool:
            results = list(pool.map(gate.feed, [json.dumps(a[-1])]*2))
        self.assertCountEqual([r.decision for r in results],
                              ["motion_allowed","insufficient_documentation"])
        self.assertEqual(gate.records[1].reasons, ("duplicate_position",))
        self.assertEqual(gate.records, sg.Gate.recover(BATCH, gate.journal))
        self.assertEqual(sum(r.decision == "motion_allowed" for r in gate.records), 1)

    def test_phase_specific_failures(self):
        cases = [(1, "direction", True, "direction"), (1, "result", None, "step_result"),
                 (1, "begin", 21, "step_time"), (5, "settled", False, "not_settled"),
                 (5, "reset_count", True, "reset_count"), (5, "ms", 4151, "rest_late"),
                 (106, "duration", 1199, "return_duration"), (107, "ms", 15830, "return_time"),
                 (108, "ms", 15811, "start_gap")]
        for index,key,v,reason in cases:
            with self.subTest(reason=reason):
                rows = stream()
                rows[index][key] = v
                if key == "ms":
                    rows[index].update(sync_ms=v, stamps=[v]*6)
                self.denied(rows, reason)
        rows = stream()
        rows[6]["stamps"][0] -= 1
        self.denied(rows, "sample_gap")
        rows = stream()
        rows[106].update(ms=14251, sync_ms=14251, stamps=[14251]*6)
        self.denied(rows, "preflight_late")
        rows = stream()
        change(rows[106], pose(0,6))
        self.denied(rows, "preflight_window")
        p = pose()
        p[0] += 25
        self.denied(stream(final=p), "axis_tolerance")
        self.denied(stream(final=pose(0,0,11)), "pitch_deviation")

    def test_independent_thresholds_are_not_averaged(self):
        rows = stream(final=pose(5))
        for e in rows[-3:]:
            e["independent"][1] += 1
        self.denied(rows, "independent_start_window")
        rows = stream()
        rows[12]["independent"][0] += 1
        rows[13]["independent"][0] -= 1
        self.denied(rows, "independent_rest_unstable")
        gate = sg.Gate(BATCH)
        a = stream()
        run(a, gate)
        b = next_stream(a, final=pose(0,1))
        for e in b[-3:]:
            e["independent"][2] += 1
        self.assertEqual(run(b, gate).reasons, ("independent_pair_gap_002",))

    def test_reversal_even_with_matching_direction_bit(self):
        self.denied(stream(elbow=(2005,2003)), "direction_anomaly")
        a = stream()
        a[0]["pose"][1] = a[0]["independent"][1] = a[1]["before"][1] = 1930
        a[1]["direction"] = 1
        self.denied(a, "direction_anomaly")

    def test_explicit_protection_beats_missing_evidence(self):
        for kind in ("confirm","step","commit"):
            r = self.denied([dict(kind=kind, clearance_ok=False)], "clearance_ok_failed")
            self.assertEqual(r.decision, "aborted_protection")

    def test_fixed_seed_corrupted_prefixes(self):
        rng = random.Random(20261222)
        a = [json.dumps(e) for e in stream()]
        for _ in range(120):
            i = rng.randrange(len(a))
            raw = list(a)
            mode = rng.randrange(5)
            if mode == 0:
                del raw[i]
            elif mode == 1:
                raw[i] = raw[(i+1)%len(a)]
            elif mode == 2:
                raw[i] = json.dumps(dict(json.loads(raw[i]), session_hash="f"*64))
            elif mode == 3:
                raw[i] = json.dumps(dict(kind=rng.choice(sg.INTERRUPTS)))
            else:
                raw[i] = json.dumps(dict(json.loads(raw[i]), revision=i))
            gate = sg.Gate(BATCH)
            for line in raw:
                if gate.feed(line):
                    break
            records = gate.finish()
            self.assertEqual(records, sg.Gate.recover(BATCH, gate.journal))
            self.assertFalse(any(r.credential or r.decision == "motion_allowed" for r in records))
            self.assertEqual({r.seq for r in records}, set(range(1,49)))
            self.assertEqual(len(records), 48)


class HistoryTests(unittest.TestCase):
    def test_no_retroactive_eligibility(self):
        pair = dict(readable=True, gap=[1,2], same_reset=True)
        row = dict(sc.schedule()[0], status="completed", warnings=[], hold=[],
                   endpoint_median_meta=dict(reason="模型下偏超限"))
        r = history.classify(row, pair)
        self.assertFalse(r["eligible"])
        self.assertEqual(r["reasons"][:3], ["offline_median_alert", "hold_missing", "pair_gap_002"])
        row.update(warnings=["alert"], hold=["alert"])
        self.assertEqual(history.classify(row,pair)["reasons"][0], "platform_hold_alert")
        row.update(warnings=[], hold=["pass"], endpoint_median_meta=dict(reason=""))
        r = history.classify(row, dict(pair, gap=[0,0]))
        self.assertEqual(r["decision"], "insufficient_documentation")
        self.assertFalse(r["eligible"])

    def test_abort_and_absence(self):
        row = dict(sc.schedule()[41], status="failed", reason="bad_reads", pre_meta=dict(dp=[-1,2,-5]),
                   platform_meta=dict(dp=[-1,10,-5], reason="模型下偏超限"), stop="已停止复现")
        r = history.classify(row,{})
        self.assertEqual(r["decision"], "aborted_protection")
        self.assertEqual(r["reasons"][:2], ["platform_stop", "endpoint_absent"])
        row = dict(sc.schedule()[0], status="not_started", gate_reason="not_stable", pre=pose())
        r = history.classify(row,{})
        self.assertTrue(r["preparation_observed"])
        self.assertIn("run_missing", r["reasons"])
        self.assertIsNone(r["start_dp"])
        self.assertIsNone(r["hold"])

    def test_output_boundary_and_identity(self):
        for bad in ("../gate", "gate/a", "logs", "gate-..", "gate:stream"):
            with self.assertRaises(ValueError):
                history.destination(bad)
        rows = sc.schedule()
        rows[0]["seq"] = True
        with self.assertRaisesRegex(ValueError, "身份"):
            history.replay(dict(rows=rows))
