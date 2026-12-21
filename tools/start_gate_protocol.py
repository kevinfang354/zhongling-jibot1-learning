"""Deterministic R19 evidence validator. No I/O, platform imports, or actuation.

Only the preparation study is modelled. motion_allowed is a hypothetical
decision at the cut point. It is never an instruction or a transferable token.
"""
from dataclasses import dataclass
import json
import math
import re
from threading import Lock


START = (1329, 1959, 2007, 656, 1425, 1413)
TOLERANCE = (24, 18, 18, 30, 24, 60)
STEPS = ((1, 1934), (1, 1956), (2, 1982), (2, 1999))
ORDERS = tuple(("EF FE FE EF FE FE EF EF EF FE FE EF "
                "EF FE EF FE EF FE FE EF FE EF EF FE").split())
# Synthetic observation contract in ms, not hardware timing recommendations.
FRESH, GAP, TTL = 50, 100, 60000
INTERRUPTS = ("estop", "protection", "platform_alert", "disconnect", "intervention",
              "parameter_change", "session_change", "version_change", "wait")
COMMON = "batch_id plan_hash params_hash session_hash version seq pair pos_in_pair block order letter group"
FRAME = "pose stamps independent sync_ms clearance_ok path_ok"
FIELDS = {
    "confirm": "confirmed idle previous",
    "step": "axis command duration begin before direction result",
    "rest": "reset_count settled",
    "sample": "",
    "return": "duration",
    "start": "",
    "commit": "hold hold_ms",
}


class Rejection(ValueError):
    def __init__(self, *reasons, status="insufficient_documentation", freeze=True):
        super().__init__(*reasons)
        self.status, self.freeze = status, freeze


def require(ok, reason):
    if not ok:
        raise Rejection(reason)


def integer(x, low=0, high=2**63-1):
    return type(x) is int and low <= x <= high


def vector(x, low=500, high=2500):
    return type(x) is list and len(x) == 6 and all(integer(p, low, high) for p in x)


def unique(items):
    out = {}
    for k, v in items:
        require(k not in out, "duplicate_key")
        out[k] = v
    return out


def decode(raw):
    require(type(raw) is str, "json_required")
    try:
        event = json.loads(raw, object_pairs_hook=unique)
    except Rejection:
        raise
    except (ValueError, RecursionError):
        raise Rejection("invalid_json") from None
    require(type(event) is dict and type(event.get("kind")) is str, "invalid_event")
    return event


@dataclass(frozen=True, slots=True)
class Batch:
    batch_id: str
    plan_hash: str
    params_hash: str
    session_hash: str
    version: int

    def __post_init__(self):
        require(type(self.batch_id) is str and re.fullmatch(r"[A-Za-z0-9_-]{1,64}", self.batch_id),
                "batch_id")
        for h in (self.plan_hash, self.params_hash, self.session_hash):
            require(type(h) is str and re.fullmatch("[0-9a-f]{64}", h), "hash")
        require(integer(self.version, 1), "version")

    def identity(self, seq):
        require(integer(seq, 1, 48), "seq")
        pair, i = divmod(seq-1, 2)
        order = ORDERS[pair]
        letter = order[i]
        return dict(batch_id=self.batch_id, plan_hash=self.plan_hash, params_hash=self.params_hash,
                    session_hash=self.session_hash, version=self.version, seq=seq, pair=pair+1,
                    pos_in_pair=i+1, block=pair//4+1, order=order, letter=letter,
                    group="full" if letter == "F" else "elbow")


@dataclass(frozen=True, slots=True)
class Credential:
    batch: Batch
    seq: int
    reset_count: int
    pose: tuple
    independent: tuple
    issued_ms: int
    expires_ms: int
    revision: int


@dataclass(frozen=True, slots=True)
class Record:
    batch: Batch
    seq: int
    decision: str
    reasons: tuple
    preparation_observed: bool
    events: tuple
    credential: Credential | None = None

    @property
    def identity(self):
        return self.batch.identity(self.seq)


def height(p):
    # Mirror validate_model.firmware_tip Z without importing the device/CAD stack.
    a, b, c = (math.radians((p[i]-1500)*(270/2000) + (90 if i == 1 else 0))
               for i in (1, 2, 3))
    return 110 + 105*math.sin(a) + 75*math.sin(a-b) + 190*math.sin(c+a-b)


def window(rows, phase):
    """Check all samples, not just endpoints. Model thresholds at f8ece55."""
    heights = [height(p) for p in rows]
    spans = [max(col)-min(col) for col in zip(*rows)]
    dz = max(heights)-min(heights)
    errors = [max(abs(p[i]-v) for p in rows) for i, v in enumerate(START)]
    problems = []
    if (min(heights)-height(START) < -4 or dz > 2 or max(spans[1:4]) > 5
            or max(errors[1:4]) > 12):
        problems.append("model_alert")
    if any(x > lim for x, lim in zip(errors, TOLERANCE)):
        problems.append("axis_tolerance")
    if max(spans) > 1 or dz > .5:
        problems.append(phase+"_unstable")
    if max(errors[1:3]) > 5:
        problems.append(phase+"_window")
    if max(errors[1:4]) > 10:
        problems.append("pitch_deviation")
    return problems


def check_frame(e, last):
    t = e["ms"]
    require(vector(e["pose"]), "axis_read")
    require(vector(e["stamps"], max(last+1, t-FRESH), t), "stale_read")
    require(vector(e["independent"]), "independent_read")
    require(integer(e["sync_ms"], max(last+1, t-FRESH), t), "sync_time")
    for key in ("clearance_ok", "path_ok"):
        require(type(e[key]) is bool, key)
    require(all(abs(a-b) <= 1 for a,b in zip(e["pose"], e["independent"])), "measurement_conflict")


class Gate:
    """One owner per frozen batch. feed takes one JSON string under a lock."""

    def __init__(self, batch):
        require(type(batch) is Batch, "batch")
        self._batch = batch
        self._lock = Lock()
        self._records = []
        self._journal = []
        self._last = -1
        self._first = None
        self._reset()

    def _reset(self):
        self._phase = "confirm"
        self._events = []
        self._prepared = False
        self._index = self._attempts = 0
        self._rest = []
        self._start = []
        self._rest_independent = []
        self._start_independent = []

    @property
    def journal(self):
        with self._lock:
            return tuple(self._journal)

    @property
    def records(self):
        with self._lock:
            return tuple(self._records)

    def _seal(self, decision, reasons=(), credential=None):
        record = Record(self._batch, len(self._records)+1, decision, reasons,
                        self._prepared, tuple(self._events), credential)
        self._records.append(record)
        self._first = credential
        self._reset()
        return record

    def _close(self, reason):
        self._first = None
        while len(self._records) < 48:
            if self._events:
                self._seal("insufficient_documentation", ("incomplete_"+self._phase, reason))
            else:
                self._seal("unattempted", (reason,))

    def finish(self):
        with self._lock:
            self._close("end_of_input")
            return tuple(self._records)

    @classmethod
    def recover(cls, batch, journal):
        """Audit a saved prefix. Never resume a batch or re-emit a decision."""
        gate = cls(batch)
        for raw in journal:
            gate.feed(raw)
        return gate.finish()

    def feed(self, raw):
        """Return None while pending, a sealed record on decision, or raise if closed."""
        with self._lock:
            require(len(self._records) < 48, "batch_closed")
            line = raw if type(raw) is str else None
            self._journal.append(line)
            self._events.append(line)
            try:
                e = decode(raw)
                result = self._accept(e)
                self._last = e["ms"]
                return result
            except Rejection as failure:
                if not failure.freeze:
                    self._last = e["ms"]
                record = self._seal(failure.status, failure.args)
                if failure.freeze:
                    self._close("batch_frozen")
                return record

    def _accept(self, e):
        kind = e["kind"]
        seq = len(self._records)+1
        if kind == "step" and integer(e.get("seq")) and e["seq"] == seq:
            self._prepared = True  # retain evidence even when the step fails validation
        if kind in INTERRUPTS:
            raise Rejection(kind, status="not_started" if kind == "wait" else "aborted_protection")
        if kind == "commit" and e.get("hold") == "alert":
            raise Rejection("hold_alert", status="aborted_protection")
        for key in ("clearance_ok", "path_ok"):
            if e.get(key) is False:
                raise Rejection(key+"_failed", status="aborted_protection")
        require(kind in FIELDS, "unknown_event")
        expected = set((COMMON+" kind ms revision "+FRAME+" "+FIELDS[kind]).split())
        require(set(e) == expected, "fields_"+kind)
        for key, v in self._batch.identity(seq).items():
            if type(e[key]) is not type(v) or e[key] != v:
                raise Rejection("duplicate_position" if key == "seq" and integer(e[key], 1, seq-1)
                                else "identity_"+key)
        require(integer(e["revision"], 1) and e["revision"] == len(self._journal), "revision")
        t = e["ms"]
        require(integer(t) and t > self._last, "time_order")
        require(kind == self._phase, "expected_"+self._phase)
        if seq % 2 == 0:
            if self._first is None:
                raise Rejection("first_missing", status="not_started", freeze=False)
            require(self._first.batch == self._batch and self._first.seq == seq-1, "first_identity")
            if t >= self._first.expires_ms:
                raise Rejection("first_expired", status="not_started")
        check_frame(e, self._last)
        return getattr(self, "_on_"+kind)(e)

    def _on_confirm(self, e):
        require(vector(e["previous"]), "previous_pose")
        for key in ("confirmed", "idle"):
            require(type(e[key]) is bool, key)
            if not e[key]:
                raise Rejection("unconfirmed" if key == "confirmed" else "busy",
                                status="not_started", freeze=False)
        self._pose = e["pose"]
        self._independent = e["independent"]
        self._phase = "step"

    def _on_step(self, e):
        axis, target = STEPS[self._index]
        require(integer(e["axis"]) and e["axis"] == axis, "step_axis")
        require(vector(e["before"]) and e["before"] == self._pose, "step_before")
        before = self._pose[axis]
        error = target-before
        command = target if not self._attempts else target+max(-80, min(80, error))
        duration = 800 if not self._attempts else max(180, min(600, abs(error)*12))
        require(integer(e["command"]) and e["command"] == command, "step_command")
        require(integer(e["duration"]) and e["duration"] == duration, "step_duration")
        require(integer(e["begin"], self._last+1, self._last+GAP), "step_begin")
        due = e["begin"]+duration+200
        require(min(e["stamps"]+[e["sync_ms"]]) >= due and e["ms"] <= due+GAP, "step_time")
        actual = e["pose"][axis]
        require(integer(e["direction"], -1, 1), "direction")
        result = e["result"]
        require(result in ("band", "correct", "limit", "pending", "overwritten"), "step_result")
        if result in ("pending", "overwritten"):
            raise Rejection("loop_"+result, status="not_started")
        expected = "band" if abs(target-actual) <= 4 else "limit" if self._attempts == 2 else "correct"
        require(result == expected, "loop_conflict")
        reasons = []
        if result == "limit":
            reasons.append("loop_limit")
        measured = e["independent"][axis] - self._independent[axis]
        if (e["direction"] != (actual > before)-(actual < before)
                or e["direction"] != (command > before)-(command < before)
                or e["direction"] != (measured > 0)-(measured < 0)
                or e["direction"] != (-1 if self._index % 2 == 0 else 1)):
            reasons.append("direction_anomaly")
        if reasons:
            raise Rejection(*reasons, status="not_started")
        self._pose = e["pose"]
        self._independent = e["independent"]
        if result == "correct":
            self._attempts += 1
        else:
            self._index += 1
            self._attempts = 0
            if self._index == len(STEPS):
                self._phase = "rest"

    def _on_rest(self, e):
        require(e["settled"] is True, "not_settled")
        require(e["ms"]-self._last <= GAP, "rest_late")
        n = e["reset_count"]
        require(integer(n, 0, 48), "reset_count")
        if n != 1:
            reasons = ["reset_budget"]
            if self._first and n != self._first.reset_count:
                reasons.insert(0, "reset_mismatch")
            raise Rejection(*reasons, status="not_started")
        self._resets = n
        self._rest_ms = e["ms"]
        self._initial_stamps = e["stamps"]+[e["sync_ms"]]
        self._sample_stamps = self._initial_stamps
        self._phase = "sample"
        self._observe(e, self._rest, "rest")

    def _observe(self, e, rows, phase):
        independent = self._start_independent if rows is self._start else self._rest_independent
        rows.append(e["pose"])
        independent.append(e["independent"])
        reasons = window(rows, phase)
        other = window(independent, phase)
        alarm = ("model_alert", "axis_tolerance")
        # A one-pulse discrepancy must not mask a threshold crossing.
        reasons.extend("independent_"+reason for reason in other if reason not in reasons)
        if reasons:
            reasons.sort(key=lambda r: r.removeprefix("independent_") not in alarm)
            if reasons[0].removeprefix("independent_") in alarm:
                raise Rejection(*reasons, status="aborted_protection")
            raise Rejection(*reasons, status="not_started", freeze=False)

    def _on_sample(self, e):
        elapsed = e["ms"]-self._rest_ms
        require(e["ms"]-self._last <= GAP and elapsed <= 10000, "rest_gap")
        stamps = e["stamps"]+[e["sync_ms"]]
        require(all(b-a <= GAP for a,b in zip(self._sample_stamps, stamps)), "sample_gap")
        self._sample_stamps = stamps
        self._observe(e, self._rest, "rest")
        if elapsed == 10000:
            require(all(b-a >= 10000 for a,b in zip(self._initial_stamps, stamps)), "rest_short")
            self._phase = "return"

    def _on_return(self, e):
        require(e["ms"]-self._last <= GAP, "preflight_late")
        self._observe(e, self._rest, "preflight")
        # For an in-tolerance pose the archived approach always takes the minimum.
        require(integer(e["duration"]) and e["duration"] == 1200, "return_duration")
        self._due = e["ms"]+e["duration"]+350
        self._phase = "start"

    def _on_start(self, e):
        if not self._start:
            require(min(e["stamps"]+[e["sync_ms"]]) >= self._due
                    and e["ms"] <= self._due+GAP, "return_time")
        else:
            require(e["ms"]-self._last == GAP, "start_gap")
        self._observe(e, self._start, "start")
        if len(self._start) == 2:
            self._phase = "commit"

    def _on_commit(self, e):
        t = e["ms"]
        require(e["hold"] in ("pass", "missing", "late"), "hold_value")
        require(e["hold"] == "pass", "hold_"+e["hold"])
        require(e["ms"]-self._last == GAP, "commit_delay")
        require(integer(e["hold_ms"], max(e["stamps"]+[e["sync_ms"]]), t), "hold_time")
        self._observe(e, self._start, "start")
        seq = e["seq"]
        credential = None
        if seq % 2:
            credential = Credential(self._batch, seq, self._resets, tuple(e["pose"]), tuple(e["independent"]),
                                    t, t+TTL, e["revision"])
        else:
            reasons = [f"pair_gap_{i:03}" for i in (1, 2)
                       if abs(self._first.pose[i]-e["pose"][i]) > 1]
            reasons.extend(f"independent_pair_gap_{i:03}" for i in (1, 2)
                           if abs(self._first.independent[i]-e["independent"][i]) > 1
                           and f"pair_gap_{i:03}" not in reasons)
            if reasons:
                raise Rejection(*reasons, status="not_started", freeze=False)
        return self._seal("motion_allowed", credential=credential)
