"""只读预检，默认不连接。所有设备事务均为一次性白名单查询。"""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from experiments import plans
from experiments.analysis.common import BASE, require
from experiments.validate_run import loads
from jibot import protocol

CHECKLIST = ("急停已核验", "独立断动力可用", "全程净空已核实", "手已撤离")
BUS = b"$BUS:000!"
ALLOWED = {protocol.IPV, BUS, *(protocol.prad(i) for i in range(6))}


def writable(folder):
    if not folder.is_dir() or not os.access(folder, os.W_OK):
        return False
    if os.name != "nt":
        return True
    # Windows 的 os.access 不检查目录 ACL。只申请 FILE_ADD_FILE 权限并打开现有目录。
    import ctypes
    from ctypes import wintypes as wt
    api = ctypes.WinDLL("kernel32", use_last_error=True)
    create = api.CreateFileW
    create.argtypes = [wt.LPCWSTR, wt.DWORD, wt.DWORD, wt.LPVOID, wt.DWORD, wt.DWORD, wt.HANDLE]
    create.restype = wt.HANDLE
    handle = create(str(folder.resolve()), 2, 7, None, 3, 0x02000000, None)
    if handle == wt.HANDLE(-1).value:
        return False
    api.CloseHandle.argtypes = [wt.HANDLE]
    api.CloseHandle(handle)
    return True


def local(experiment, plan, backup, min_bytes, runs=BASE/"runs"):
    errors = []
    try:
        dirty = subprocess.check_output(["git", "--no-optional-locks", "status", "--porcelain"], cwd=BASE)
        if dirty:
            errors.append("Git 工作区不干净")
        if experiment != "E4" or plan:
            require(plan is not None, "缺少待用计划")
            data = loads(plan.read_text("utf-8-sig"))
            require(data["manifest"]["experiment"] == experiment, "实验与计划不匹配")
            plans.verify(data, plans.head())
    except (OSError, subprocess.SubprocessError, KeyError, TypeError, ValueError, OverflowError) as exc:
        errors.append(f"版本或计划检查失败（{exc}）")
    if type(min_bytes) is not int or min_bytes <= 0:
        errors.append("须给定正的磁盘预算字节数")
    if runs.resolve() == backup.resolve() or runs.resolve() in backup.resolve().parents:
        errors.append("备份须在 runs 之外")
    for name, folder in (("runs", runs), ("备份", backup)):
        try:
            if not writable(folder):
                errors.append(f"{name} 目录不存在或无新建文件权限")
            elif shutil.disk_usage(folder).free < min_bytes:
                errors.append(f"{name} 磁盘空间不足")
        except OSError as exc:
            errors.append(f"{name} 目录检查失败（{exc}）")
    return errors


def query(link, frame):
    require(frame in ALLOWED, "非只读查询")
    require(link.write(frame) == len(frame), "串口短写")
    reply = link.read_until(b"!", 512).strip()
    require(reply.endswith(b"!"), f"{frame.decode()} 超时或回包截断")
    return reply


def version(link):
    reply = query(link, protocol.IPV)
    require(reply in (b"@IPV1!", b"@IPV2!"), "IPV 回包不符")
    return reply.decode()


def read_axis(link, axis, ipv):
    if axis == 0 and ipv == "@IPV1!":
        match = protocol.BUS_HEX_RE.fullmatch(query(link, BUS))
        require(match is not None, "000 诊断失败")
        raw = bytes.fromhex(match[1].decode("ascii"))
        value = protocol.base_value(raw)
    else:
        raw = query(link, protocol.prad(axis))
        value = protocol.read_value(axis, raw)
        require(value is not None and raw == f"#{axis:03d}P{value:04d}!".encode(),
                f"{axis:03d} 回包无效")
    require(value is not None and 500 <= value <= 2500, f"{axis:03d} 回读无效或越界")
    return value


def inspect(link):
    ipv = version(link)
    return ipv, [read_axis(link, axis, ipv) for axis in range(6)]


def open_link(port):
    import serial
    from serial.tools.list_ports import comports
    require(port in {item.device for item in comports()}, "指定串口不存在")
    device = serial.Serial(port=None, baudrate=115200, timeout=.5, write_timeout=.3)
    device.dtr = device.rts = False
    device.port = port
    device.open()
    return device


def probe(port, confirmations, opener=open_link):
    require(len(confirmations) == len(CHECKLIST) and all(x is True for x in confirmations),
            "人工清单未逐项确认")
    require(bool(port), "须指定串口")
    link = opener(port)
    try:
        return inspect(link)
    finally:
        link.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description="只读上机前检查，不运动、不复位、不重试")
    parser.add_argument("--experiment", choices=["E1", "E2", "E3", "E4"], default="E4")
    parser.add_argument("--backup", type=Path, help="已存在的独立备份目录")
    parser.add_argument("--min-bytes", type=int, help="本批原件与预留空间预算，分别检查两处")
    parser.add_argument("--plan", type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--dry-run", action="store_true", help="仅离线检查，绝不枚举或打开串口")
    mode.add_argument("--port", help="现场人工确认后用于只读查询的串口")
    args = parser.parse_args(argv)
    if not args.backup or args.min_bytes is None:
        print("未指定 --backup 或 --min-bytes，磁盘与备份检查未完成")
        return 1
    errors = local(args.experiment, args.plan, args.backup, args.min_bytes)
    for error in errors:
        print(error)
    if args.dry_run:
        print("离线检查，未确认或连接设备，不能放行。人工清单为" + "、".join(CHECKLIST))
        return int(bool(errors))
    if errors:
        return 1
    try:
        confirmed = [input(f"{item}？逐项输入“确认”继续 ").strip() == "确认" for item in CHECKLIST]
        ipv, values = probe(args.port, confirmed)
    except (OSError, EOFError, ValueError) as exc:
        print(f"预检失败（{exc}），已停止查询")
        return 1
    print(f"只读回包 {ipv}，六轴 P {values}。仍须按 SOP 独立授权。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
