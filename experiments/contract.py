"""schema 1 的 v2 入库合同。单次物理判据直接使用预注册 measure，不重写批次统计。"""
from datetime import datetime
from math import isfinite
import re

from .analysis import e1, e2, e3, e4, e5, e6
from .analysis.common import Run
from .recorder import BASE, digest

VERSION = 2
MODULES = dict(E1=e1, E2=e2, E3=e3, E4=e4, E5=e5, E6=e6)


def text(x):
    return isinstance(x, str) and bool(x.strip())


def numeric(x):
    return type(x) in (float, int) and isfinite(x)


def integer(x):
    return type(x) is int and x >= 0


def pulse(x):
    return integer(x) and 500 <= x <= 2500


def pair(x):
    return isinstance(x, list) and len(x) == 2 and all(map(numeric, x))


def pose(x):
    return isinstance(x, list) and len(x) == 6 and all(map(pulse, x))


def utc(x):
    return text(x) and datetime.fromisoformat(x).utcoffset().total_seconds() == 0


def sha(x):
    return text(x) and re.fullmatch("[a-f0-9]{64}", x)


def yes(x):
    return x is True


def passed(*keys):
    return dict.fromkeys(keys, yes)


def objects(x):
    return isinstance(x, list) and x and all(isinstance(i, dict) for i in x)


def pairs(x):
    return isinstance(x, list) and x and all(map(pair, x))


META = dict(schema=lambda x: integer(x) and x == 1, run_id=text, experiment=text,
            commit=lambda x: text(x) and re.fullmatch("[0-9a-f]{40}", x),
            dirty=lambda x: x is False, ipv=text, settings=lambda x: isinstance(x, dict) and x,
            recording_sha256=sha, started_at=utc, tags=lambda x: isinstance(x, dict))
TAGS = dict(batch=text, condition=text)
SUMMARY = dict(event_count=integer, status=lambda x: x == "ok",
               estop=lambda x: x is False, safety_ok=yes)
EVENT = dict(seq=integer, t_ms=lambda x: numeric(x) and x >= 0, kind=text)
AXIS = dict(axis=lambda x: integer(x) and x < 6)
TARGET = dict(AXIS, p=pulse, duration_ms=lambda x: integer(x) and x > 0)
PACKET = dict(frame=text, axis=lambda x: x is None, p=lambda x: x is None,
              duration_ms=lambda x: x is None)
READ = dict(AXIS, p=pulse, duration_ms=lambda x: x is None)
OPTIONAL = dict(synthetic=lambda x: type(x) is bool, endpoint=lambda x: type(x) is bool,
                reason=text, sample_s=lambda x: integer(x) and x in e4.TIMES)
END = dict(settled=yes, nominal_p=pose)
PAIR = dict(pair=lambda x: text(x) or (integer(x) and x > 0))
FRAME = dict(s=OPTIONAL["sample_s"], image=text,
             **{k+"_mm": numeric for k in e4.SOURCES})
WINDOW = dict(start_ms=numeric, end_ms=numeric, samples=pairs)
RULE = dict(frozen=yes, windows_ms=pairs, **dict.fromkeys(e5.RULE_FIELDS, numeric))
# vision 为 None 表示该组不采视觉。preview 与 E 模式的附加要求见下。
FIELDS = {
    "E1": dict(tags=dict(start_p=pulse, direction=lambda x: type(x) is int and x in e1.DIRECTIONS,
                         sweep=lambda x: integer(x) and x in e1.SWEEPS),
               summary=passed("hold_ok", "limits_ok", "no_extrapolation"), vision=None),
    "E2": dict(tags=dict(start_p=pulse), summary={}, vision=None),
    "E3": dict(tags=dict(PAIR, group=lambda x: x in e3.GROUPS,
                         stall_rule=lambda x: text(x) or (isinstance(x, dict) and x)),
               summary=dict(END, command_p=pose, stall_ms=numeric,
                            **passed("calibration_ok", "no_visual_move")),
               vision=dict(confirmed=yes, preview_available=lambda x: type(x) is bool,
                           vision_xy_mm=lambda x: x is None or pair(x),
                           relative_fk_xy_mm=lambda x: x is None or pair(x))),
    "E4": dict(tags=dict(pose=text, power=text), summary={},
               vision=dict(mm_per_px=numeric, uncertainty_mm=numeric, frames=objects,
                           **passed("same_plane", "fixed_view", "zero_stable", "clearance_verified"))),
    "E5": dict(tags=dict(PAIR, group=lambda x: x in e5.GROUPS, firmware_sha256=sha,
                         stall_rule=lambda x: isinstance(x, dict)),
               summary=dict(END, start_ack=text, **passed("lease_ok", "no_late_abort",
                                                          "estop_verified", "no_extra_compensation")),
               vision=dict(source=text, windows=objects, synchronized=yes, fixed_view=yes)),
    "E6": dict(tags=dict(cell=text, template_id=text), summary=dict(END, **passed(*e6.CHECKS)),
               vision=dict(offset_xy_mm=pair, final_location=text, **passed(*e6.VISION))),
}
EXPERIMENTAL = dict(ipev=text)


def check(folder, files, experiment=None):
    errors = []

    def fields(path, data, spec):
        if not isinstance(data, dict):
            errors.append(f"{path} 应为对象")
            return
        for k, test in spec.items():
            if k not in data:
                errors.append(f"缺 {path}.{k}")
                continue
            try:
                if test(data[k]):
                    continue
            except (ValueError, TypeError, AttributeError, OverflowError):
                pass
            errors.append(f"{path}.{k} 无效")

    meta, s, v = (files[k] for k in ("meta.json", "summary.json", "vision.json"))
    if not isinstance(meta, dict) or not isinstance(s, dict):
        return ["meta.json 和 summary.json 必须为对象"]
    exp = experiment or meta.get("experiment")
    if not text(exp) or exp not in ("E0", *FIELDS):
        return ["meta.experiment 未识别"]
    if meta.get("experiment") != exp or meta.get("run_id") != folder.name:
        errors.append("meta.experiment 或 run_id 与指定实验或目录不符")
    old = exp == "E0"
    tags = meta.get("tags")
    if not isinstance(tags, dict):
        return errors + ["meta.tags 应为对象"]
    if old:
        fields("meta", meta, {k: META[k] for k in ("schema", "recording_sha256")})
        fields("summary", s, dict(status=lambda x: x == "historical", event_count=integer))
        if not folder.name.startswith("E0-") or v is not None:
            errors.append("E0 历史目录或 vision 不符")
    else:
        fields("meta", meta, META)
        spec = FIELDS[exp]
        fields("tags", tags, TAGS | spec["tags"])
        fields("summary", s, SUMMARY | spec["summary"])
        if "synthetic" in tags:
            fields("tags", tags, dict(synthetic=OPTIONAL["synthetic"]))
            if tags["synthetic"] and BASE in folder.resolve().parents:
                errors.append("禁止合成数据进入正式目录")
        if s.get("status") != "ok":
            fields("summary", s, dict(reason=text))
        if exp == "E5" and tags.get("group") == "E":
            fields("summary", s, EXPERIMENTAL)
        vision = spec["vision"]
        if exp == "E3" and tags.get("group") != "preview":
            vision = None
        if vision is None:
            if v is not None:
                errors.append("vision 应为 null")
        else:
            fields("vision", v, vision)
        if exp == "E5":
            fields("tags.stall_rule", tags.get("stall_rule"), RULE)
        if isinstance(v, dict):
            for key, layout in (("frames", FRAME), ("windows", WINDOW)):
                if objects(v.get(key)):
                    for i, item in enumerate(v[key]):
                        fields(f"vision.{key}[{i}]", item, layout)
    points = files["recording.json"]
    if not isinstance(points, list) or not points or digest(points) != meta.get("recording_sha256"):
        errors.append("recording.json 点列或 recording_sha256 不符")

    commands, reads = files["commands.jsonl"], files["trace.jsonl"]
    if not reads or len(commands)+len(reads) != s.get("event_count"):
        errors.append("trace 为空或 summary.event_count 不符")
    merged = []
    for name, rows, kinds in (("commands", commands, ("target", "packet")), ("trace", reads, ("read",))):
        previous = -1
        for i, row in enumerate(rows, 1):
            path = f"{name} 第{i}行"
            fields(path, row, EVENT)
            if not isinstance(row, dict):
                continue
            seq, kind = row.get("seq"), row.get("kind")
            if integer(seq):
                if seq <= previous:
                    errors.append(f"{path} seq 乱序")
                previous = seq
                merged.append(row)
            if kind not in kinds:
                errors.append(f"{path} kind 错误")
            elif kind == "read":
                layout = READ.copy()
                if row.get("p") is None and (old or exp == "E2"):
                    layout["p"] = lambda x: x is None
                    if not old:
                        layout["reason"] = text
                if exp == "E4" and row.get("axis") in e4.AXES:
                    layout["sample_s"] = OPTIONAL["sample_s"]
                if "endpoint" in row:
                    layout["endpoint"] = OPTIONAL["endpoint"]
                fields(path, row, layout)
            else:
                fields(path, row, TARGET if kind == "target" else PACKET)
    last = 0
    for i, row in enumerate(sorted(merged, key=lambda e: e["seq"])):
        if i != row["seq"]:
            errors.append(f"seq 不连续，期望 {i}")
            break
        t = row.get("t_ms")
        if type(t) in (float, int):
            if t < last:
                errors.append(f"seq {i} t_ms 回退")
            last = t
    if not errors and "endpoint_reads" in s:
        expected = [[r["p"] for r in reads if r["axis"] == axis and r.get("endpoint") is True]
                    for axis in range(6)]
        if expected != s["endpoint_reads"]:
            errors.append("summary.endpoint_reads 与 trace 不符")
    if not errors and not old:
        try:
            MODULES[exp].measure(Run(meta, tags, s, v, commands, reads))
        except (KeyError, TypeError, ValueError, IndexError, AttributeError, OverflowError) as exc:
            errors.append(f"{exp} 单次判据不符（{exc}）")
    return errors
