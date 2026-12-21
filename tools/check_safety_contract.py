"""只读核对 ad418f4 已审阅的保护代码。变动须人工复审，不执行被查源码。"""
import ast
from pathlib import Path
import subprocess
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tools.verify_experiment_archive import BASE
from tools.offline_report import ROOT, read_json

# 比较完整函数体，避免保护条件仍在、但提前 return 或调用移到写入之后的假通过。
CONTRACT = {
    "twin_server.py": {
        "复现入口逐项确认和急停分派": "do_POST _drain_commands _stop",
        "连接、原路径和计划检查，native 与板上模式核验 IP": "_start_playback _probe_ip",
        "超时中止、取消并发 DST": "_native_tick _cancel_playback",
        "回读保持、补发目标及底座时长保护": "_service_playback _safe_target _service_hold",
        "卸力逐轴单帧 PULK": "_set_teaching",
        "视觉抓取要求已张开、预夹与二段夹紧限幅": "_start_route_pick _service_grip",
        "常规闭环跳过腕轴，标定另行处理": "_service_corrections",
    },
    "jibot/config.py": {
        "高度下限关闭，下偏与波动限制保留": "FLOOR_GUARD DROP_MM SPAN_MM",
        "速度、加速度和闭环、夹爪出厂配置": "RATE ACCEL default_settings",
    },
    "jibot/protocol.py": {"IP 回包识别": "ip_version"},
    "hold_guard.py": {"保持与路径异常拦截": "require warning metrics z height_floor_enabled"},
    "smooth_motion.py": {
        "000 单帧且至少 300 ms，同轴不重叠，路径必查": "BASE_MIN_MS check_events plan",
        "平滑端点只补 000/001/002/004，001 系数 2.0": "FIX_AXES endpoint_fix AXIS_FIX_DEFAULTS params_for",
        "005 排除前馈，保留加加速度与档位限制": "_bias_events JERK TIERS",
    },
    "tools/derive_e5_rule.py": {"候选规则 frozen=False": "derive main"},
    "experiments/analysis/e5.py": {"分析要求已冻结、租约与急停证据": "measure"},
}


def symbols(source):
    tree = ast.parse(source)
    result = {}
    for node in ast.walk(tree):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            names = [node.name]
        elif isinstance(node, (ast.AnnAssign, ast.AugAssign)) and isinstance(node.target, ast.Name):
            names = [node.target.id]
        elif isinstance(node, ast.Assign):
            names = [t.id for t in node.targets if isinstance(t, ast.Name)]
        else:
            continue
        for name in names:
            result.setdefault(name, []).append(node)
    return result


def compare(source, baseline, rules):
    actual, expected = symbols(source), symbols(baseline)
    for label, names in rules.items():
        missing, changed = [], []
        for name in names.split():
            if name not in actual or name not in expected:
                missing.append(name)
            elif list(map(ast.dump, actual[name])) != list(map(ast.dump, expected[name])):
                changed.append(name)
        yield label, ("未找到实现 " + ", ".join(missing) if missing else
                      "与基线不同，须复审 " + ", ".join(changed) if changed else "一致")


def settings(path):
    data = read_json(path)
    return (data["closed_loop_skip"] == [3] and data["axes"]["005"]["zero"] == 1500
            and data["jaw"] == dict(open=1240, closed=1444, grip=1384, squeeze=8, max_deg=35))


def audit(root=ROOT):
    results = {}
    for file, rules in CONTRACT.items():
        try:
            baseline = subprocess.check_output(["git", "-C", str(root), "show", BASE+":"+file],
                                               encoding="utf8")
            results.update(compare((root/file).read_text("utf-8-sig"), baseline, rules))
        except (OSError, SyntaxError, ValueError, subprocess.CalledProcessError) as exc:
            results[file] = f"未找到实现或无法核对基线 {exc}"
    for file, terms in [("experiments/README.md", ("E5_firmware。仍暂停", "未定不得启动")),
                        ("docs/参数手册.md", ("FLOOR_GUARD", "False", "取消平台操作的高度下限拦截"))]:
        try:
            lines = (root/file).read_text("utf-8").splitlines()
            results[file] = "一致" if any(all(t in line for t in terms) for line in lines) else "未找到说明"
        except (OSError, UnicodeError) as exc:
            results[file] = str(exc)
    try:
        results["保存的跳轴、夹爪零位与限幅"] = "一致" if settings(root/"twin_settings.json") else "配置不符"
    except (KeyError, TypeError, OSError, ValueError) as exc:
        results["twin_settings.json"] = f"无法核对 {exc}"
    return results


def main():
    results = audit()
    for label, status in results.items():
        print(label, status)
    print("边界仅限所列实现。1500 是零位，当前视觉抓取限于配置闭合值，并无全局禁止 1500 的实现。"
          "E5 暂停为规程要求，未验证设备租约或物理急停。")
    return int(any(v != "一致" for v in results.values()))


if __name__ == "__main__":
    raise SystemExit(main())
