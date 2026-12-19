"""主机与控制器的字节格式。这里不发送命令。"""
from binascii import crc_hqx
import re

import numpy as np
import hold_guard

AXIS_NAMES = ("底座", "肩关节", "肘关节", "腕俯仰", "腕旋转", "夹爪")
# 003 (wrist pitch) has visible backlash/deadband on this arm: a uniform 18 P
# check aborts otherwise normal routes, while the additive closed loop makes it
# worse (834 -> 875 -> corrected 793 -> 784).  Give each axis its own window.
AXIS_TOLERANCE = {0: 24, 1: 18, 2: 18, 3: 30, 4: 24, 5: 60}


PRAD_RE = re.compile(r"#(\d{3})P(\d{4})!")
BUS_HEX_RE = re.compile(rb"@BUS:000:TX=1:RX=\d+:ERR=00:MS=\d+:HEX=([0-9A-Fa-f]+)!")
BASE_RE = re.compile(rb"(?:#000P|@000P-P)(\d{4})!")


IPV = b"$IPV!"
IPQ = b"$IPQ!"
IP_GO = b"@IPGO!"


def ip_version(reply):
    return 2 if b"@IPV2!" in reply else 1 if b"@IPV1!" in reply else 0


def ip_target(reply):
    match = re.search(rb"@IPR:([0-9]{24})!", reply)
    if not match:
        return None
    pose = [int(match[1][i:i+4]) for i in range(0, 24, 4)]
    if not all(500 <= x <= 2500 for x in pose):
        raise ValueError("STM32 返回无效目标")
    return pose


def position(axis, pulse, duration):
    return f"#{axis:03d}P{pulse:04d}T{duration:04d}!"


def group(frames):
    return ("{" + "".join(frames) + "}").encode("ascii")


def prad(axis):
    return f"#{axis:03d}PRAD!".encode("ascii")


def read_value(axis, buf):
    match = re.search(rf"#{axis:03d}P(\d{{4}})!".encode("ascii"), buf)
    return int(match.group(1)) if match else None


def base_value(raw):
    for found in BASE_RE.finditer(raw):
        pulse = int(found.group(1))
        if 500 <= pulse <= 2500:
            return pulse
    return None

def _checked(body):
    return body + f"*{crc_hqx(body, 0xffff):04X}!".encode()


def check_cubic(points):
    """用板端同样的保形斜率检查段内姿态，线性检查仍保留。"""
    t, q = map(np.asarray, zip(*points))
    h = np.diff(t)[:, None]
    if np.any(h <= 0):
        raise ValueError("板上时间必须递增")
    q = q[:, 1:4].astype(float)
    sec = np.diff(q, axis=0) / h
    m = np.zeros_like(q)
    l, r = h[:-1], h[1:]
    a, b = sec[:-1], sec[1:]
    np.divide(3*(l+r)*a*b, (2*r+l)*b+(r+2*l)*a, out=m[1:-1], where=a*b>0)
    path = [[1500, *q[0]]]
    for i, (dt,) in enumerate(h):
        u = np.linspace(0, 1, int(np.ceil(dt/10))+1)[1:, None]
        v = 1-u
        samples = (q[i] + (q[i+1]-q[i])*u*u*(3-2*u)
                   + dt*u*v*(v*m[i]-u*m[i+1]))
        path.extend([1500, *p] for p in samples)
    hold_guard.require(path)


def packets(points):
    if not 2 <= len(points) <= 192:
        raise ValueError("插补点数无效")
    points = [(t, tuple(p)) for t, p in points]
    hold_guard.require(p for _, p in points)
    check_cubic(points)
    yield _checked(f"$IPB{len(points):03d}".encode()), b"@IPB!"
    digest = 0xffff
    prev = 0
    for i,(at,pose) in enumerate(points):
        payload = (f"{i:03d}{at-prev:04d}" + "".join(f"{p:04d}" for p in pose)).encode()
        prev = at
        digest = crc_hqx(payload, digest)
        yield _checked(b"$IPD" + payload), f"@IPD{i:03d}!".encode()
    yield _checked(f"$IPG{digest:04X}".encode()), IP_GO


def parse_upload(frame):
    """拆解单帧并验 CRC。跨帧顺序和累计摘要仍由接收状态机校验。"""
    match = re.fullmatch(rb"(\$IP(?:B[0-9]{3}|D[0-9]{31}|G[0-9A-F]{4}))\*[0-9A-F]{4}!", frame)
    if not match or _checked(match[1]) != frame:
        raise ValueError("插补帧格式或 CRC 无效")
    body = match[1]
    if body[3:4] == b"D":
        return "D", int(body[4:7]), int(body[7:11]), [int(body[i:i+4]) for i in range(11, 35, 4)]
    if body[3:4] == b"B":
        return "B", int(body[4:])
    return "G", int(body[4:], 16)
