"""离线检查语法、运动帧和隔离导入。仅显式指定 --out 时写报告。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import ast
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
EXCLUDE = {".git", "logs", "__pycache__", ".venv", "venv", "build", "dist", "node_modules", ".tox"}
FRAME = re.compile(r"P(?:\d{4}|d{4}|\{[^}]*\}|%04d)T(?:\d{4}|d{4}|\{[^}]*\}|%04d)|[$]KMS|PUL[K]|[$]DST")

# 先装设备拦截再运行任何仓库代码。即使模块捕获异常，仍保留尝试记录。
GUARD = r'''
import sys, os, threading, types
events = []
def deny(reason):
    events.append(reason)
    raise RuntimeError(reason)
def block(name):
    return lambda *a, **kw: deny("设备调用 " + name)
try:
    import serial.tools.list_ports
except ImportError:
    serial = sys.modules["serial"] = types.ModuleType("serial")
    serial.tools = sys.modules["serial.tools"] = types.ModuleType("serial.tools")
    serial.tools.list_ports = sys.modules["serial.tools.list_ports"] = types.ModuleType("serial.tools.list_ports")
serial.Serial = block("serial.Serial")
serial.tools.list_ports.comports = block("comports")
import cv2
cv2.VideoCapture = block("cv2.VideoCapture")

def guard(event, args):
    if event == "open" and (isinstance(args[0], int) or args[0] == os.devnull):
        return
    if event == "open" and args[2] & (os.O_WRONLY | os.O_RDWR | os.O_CREAT | os.O_TRUNC | os.O_APPEND):
        deny("尝试写文件 " + str(args[0]))
    if event in ("os.mkdir", "os.remove", "os.rmdir", "os.rename", "os.system", "subprocess.Popen",
                 "socket.connect", "socket.bind"):
        deny("尝试 " + event + " " + str(args[1] if event == "subprocess.Popen" else args[0]))
# Windows 的 platform.system() 首次调用会运行 ver，预热系统信息后再隔离项目导入。
import platform
platform.system()
sys.addaudithook(guard)
ready = True
'''
CHILD = r'''
import sitecustomize as g, importlib, json, os, sys, threading
if not g.ready:
    raise RuntimeError("拦截器未就绪")
sys.path[:0] = [os.getcwd(), sys.argv[2]]
before = set(threading.enumerate())
try:
    importlib.import_module(sys.argv[1])
except BaseException as exc:
    if not g.events:
        g.events.append(type(exc).__name__ + " " + str(exc))
for t in set(threading.enumerate()) - before:
    if not t.daemon:
        g.events.append("非守护线程 " + t.name)
print("AUDIT=" + json.dumps(g.events), flush=True)
os._exit(0)
'''


def files(root):
    for folder, dirs, names in os.walk(root):
        dirs[:] = sorted(set(dirs) - EXCLUDE)
        for name in sorted(names):
            yield (Path(folder)/name).relative_to(root)


def status(root):
    if not (root/".git").exists():
        return b""
    return subprocess.check_output(["git", "--no-optional-locks", "status", "--porcelain", "-z"],
                                   cwd=root, stderr=subprocess.PIPE)


def probe(root, path, shim):
    module = ".".join(path.with_suffix("").parts).removesuffix(".__init__")
    env = dict(os.environ, PYTHONPATH=str(shim), PYTHONDONTWRITEBYTECODE="1", PYTHONUTF8="1")
    try:
        proc = subprocess.run([sys.executable, "-B", "-P", "-c", CHILD, module, str(root/path.parent)],
                              env=env, cwd=root, capture_output=True, timeout=25, encoding="utf8", errors="replace")
    except subprocess.TimeoutExpired:
        return ["导入超时"]
    if proc.returncode or "AUDIT=" not in proc.stdout:
        return ["子进程失败 " + (proc.stderr.strip().splitlines() or [str(proc.returncode)])[-1]]
    return json.loads(proc.stdout.rsplit("AUDIT=", 1)[1])


def audit(root=ROOT):
    paths = [p for p in files(root) if p.suffix == ".py"]
    issues, hits, modules = [], [], {}
    for path in paths:
        try:
            text = (root/path).read_text("utf-8-sig")
            tree = ast.parse(text, str(path))
            compile(tree, str(path), "exec")
        except (SyntaxError, UnicodeError) as exc:
            issues.append(f"{path} 语法 {exc}")
            continue
        if path.parts[0] not in ("experiments", "tools", "jibot"):
            continue
        modules[path] = []
        if path.parts[0] == "jibot":
            continue
        for n, line in enumerate(text.splitlines(), 1):
            for match in FRAME.finditer(line):
                item = f"{path.as_posix()}:{n} {match[0]}"
                if path.as_posix() == "experiments/binding.py" and line.strip() == 'if frame == b"$' + 'DST!":':
                    hits.append(item + " 仅识别已发送的停止帧")
                else:
                    hits.append(item + " 需复核")
                    issues.append(item)
    before, state = set(files(root)), status(root)
    with tempfile.TemporaryDirectory() as temp:
        shim = Path(temp)
        (shim/"sitecustomize.py").write_text(GUARD, encoding="utf8")
        with ThreadPoolExecutor(max_workers=4) as pool:
            results = pool.map(lambda p: probe(root, p, shim), modules)
            for path, messages in zip(modules, results):
                modules[path] = [msg.replace(str(root)+os.sep, "") for msg in messages]
                issues.extend(f"{path.as_posix()} {reason}" for reason in modules[path])
    issues.extend(f"新增文件 {p}" for p in sorted(set(files(root))-before))
    if status(root) != state:
        issues.append("导入前后 git status --porcelain 有变化")
    return dict(syntax=len(paths), modules=modules, hits=hits, issues=issues)


def render(data):
    modules = data["modules"]
    lines = ["# 离线审计", "", "由 `python tools/audit_offline.py` 生成。只覆盖当前环境和本次导入路径。",
             f"语法检查 {data['syntax']} 个文件，独立导入 {len(modules)} 个模块，"
             f"通过 {sum(not v for v in modules.values())} 个，问题 {len(data['issues'])} 项。",
             "", "以临时 sitecustomize 拦截串口、枚举和相机调用，拒绝导入写入与外部进程。"
             "检查非守护线程、文件列表和 Git 状态。排除日志、虚拟环境和构建缓存。"
             "采集入口只允许预检白名单中的查询，静态扫描仍报告额外运动字面量。",
             "", "## 帧命中与判定", ""]
    lines.extend("- " + s for s in data["hits"] or ["无"])
    lines.extend(["", "## 失败与待复核", ""])
    lines.extend("- " + s for s in data["issues"] or ["无"])
    lines.extend(["", "## 导入通过", "", "、".join(f"`{p.as_posix()}`" for p, v in modules.items() if not v)])
    return "\n".join(lines)+"\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    result = audit()
    report = render(result)
    print(report, end="")
    if args.out:
        args.out.write_text(report, encoding="utf8", newline="\n")
    return int(bool(result["issues"]))


if __name__ == "__main__":
    raise SystemExit(main())
