"""Jibot1 IP1 protocol. Pure preparation, no device I/O."""
from binascii import crc_hqx
import numpy as np
import teach_motion as motion
import hold_guard


def _checked(body):
    return body + f"*{crc_hqx(body, 0xffff):04X}!".encode()


def prepare(recording):
    """Keep dense knots, and check the cubic (including its interior extrema)."""
    pts = motion.plan(recording, .5)
    if len(pts) > 192:
        raise ValueError("板上插补最多 192 个点，请分段示教；原记录未截断")
    t, poses = map(np.asarray, zip(*pts))
    return _cubic_limits(t,poses)


def _cubic_limits(t,poses):
    ms = np.diff(t)
    # Slopes in P/s for 001..004. Endpoints and reversals have zero slope.
    delta = np.diff(poses[:, 1:5], axis=0)
    for _ in range(24):
        h = ms[:, None] / 1000.
        v = delta / h
        slopes = np.zeros((len(t), 4))
        l, r = h[:-1], h[1:]
        a, b = v[:-1], v[1:]
        np.divide(3*(l+r)*a*b, (2*r+l)*b+(r+2*l)*a,
                  out=slopes[1:-1], where=a*b>0)
        # dq/dt = A*u^2+B*u+C; maximum |acceleration| is at a boundary.
        A = 3*(slopes[:-1]+slopes[1:]-2*v)
        B = 6*v-4*slopes[:-1]-2*slopes[1:]
        u = np.clip(np.divide(-B, 2*A, out=np.zeros_like(A), where=A!=0), 0, 1)
        peak = np.maximum(np.abs(slopes[:-1]),np.abs(slopes[1:]))
        peak = np.maximum(peak, np.abs((A*u+B)*u+slopes[:-1]))
        acc = np.maximum(np.abs(B), np.abs(2*A+B))/h
        scale = np.maximum(peak/motion.RATE[1:5], np.sqrt(acc/motion.ACCEL[1:5])).max(axis=1)
        if scale.max() <= 1.000001:
            break
        ms = np.ceil(ms*np.where(scale>1, scale*1.01, 1)).astype(int)
    else:
        raise ValueError("无法满足板上插补速度限制")
    if ms.max()>9999:
        raise ValueError("板上单段时长超限")
    return [[int(at),v.tolist()] for at,v in zip(np.r_[0,np.cumsum(ms)],poses)]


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
    yield _checked(f"$IPG{digest:04X}".encode()), b"@IPGO!"



def _edges(pts):
    """Drop only leading/trailing all-axis waits. Keep last measured pose exactly."""
    # Treat a final settle of <= 2 P as a real endpoint, with its own original dt.
    # Do not remove or retime gripper events.
    a, z = 0, len(pts)-1
    while a < z and pts[a+1][1] == pts[0][1]:
        a += 1
    if a == z:
        return pts
    tail = z
    if (pts[z][1] != pts[z-1][1] and pts[z][1][5] == pts[z-1][1][5] and
            max(abs(x-y) for x,y in zip(pts[z][1],pts[z-1][1])) <= 2):
        tail -= 1
    b = tail
    while b > a and pts[b-1][1] == pts[tail][1]:
        b -= 1
    if b <= a:
        return pts
    keep = [0]
    if a:
        keep.append(a)
    keep.extend(range(a+1,b+1))
    if b < tail:
        keep.append(tail)
    if tail < z:
        keep.append(z)
    result = [pts[0]]
    for lo,hi in zip(keep,keep[1:]):
        delay = pts[hi][0]-pts[lo][0]
        if (lo,hi) in ((0,a),(b,tail)) and pts[lo][1]==pts[hi][1]:
            delay = min(delay,500)
        result.append([result[-1][0]+delay,pts[hi][1]])
    return result


def _blend(t,q):
    """Minimize changes in secant speed on uninterrupted monotone strokes.
    Bounds are relative to the original IP2 plan, not Cartesian millimetres."""
    result=q.copy()
    dt=np.diff(t).astype(float)
    for j in range(1,5):
        raw=q[:,j]
        step=np.diff(raw)
        free=np.flatnonzero(step[1:]*step[:-1]>0)+1
        if not len(free):
            continue
        y=raw.astype(float)
        weight=dt[free-1]/(dt[free-1]+dt[free])
        for _ in range(10):
            chord=y[free-1]*(1-weight)+y[free+1]*weight
            lo=np.maximum(raw[free]-3,np.minimum(y[free-1],y[free+1])+1)
            hi=np.minimum(raw[free]+3,np.maximum(y[free-1],y[free+1])-1)
            y[free]=np.clip(.50*y[free]+.40*chord+.10*raw[free],lo,hi)
        rounded=np.rint(y).astype(int)
        before=step/dt
        after=np.diff(rounded)/dt
        if (np.array_equal(np.sign(step),np.sign(np.diff(rounded))) and
                np.sum(np.diff(after)**2)<np.sum(np.diff(before)**2)):
            result[:,j]=rounded
    return result


def _base_runs(pts):
    """Combine only isolated 000 ramps, using a common clock and <=3 P error.
    Exact extrema, timing of simultaneous moves and jaw events are retained."""
    t,q=map(np.asarray,zip(*pts))
    d=np.diff(q,axis=0)
    keep=[0]
    while keep[-1]<len(t)-1:
        i=keep[-1]
        end=i+1
        if d[i,0] and not d[i,1:].any():
            for k in range(i+2,len(t)):
                if (t[k]-t[i]>2100 or d[k-1,1:].any() or d[k-1,0]*d[i,0]<=0):
                    break
                estimate=q[i,0]+(q[k,0]-q[i,0])*(t[i+1:k]-t[i])/(t[k]-t[i])
                if np.max(np.abs(estimate-q[i+1:k,0]))<=3.0:
                    end=k
        keep.append(end)
    merged=[pts[i] for i in keep]
    # A merged slope may change boundary acceleration. Reject it if necessary.
    dt=np.diff(t[keep])/1000.
    v=np.pad(np.diff(q[keep,0])/dt,(1,1))
    span=(np.r_[dt,0]+np.r_[0,dt])/2
    return merged if np.all(np.abs(np.diff(v))<=motion.ACCEL[0]*span+1e-6) else pts


def prepare_smooth(recording, *, merge_base=True):
    """Optional IP2 profile. Preserve the original raw track and ordinary playback."""
    dense=_edges(prepare(recording))
    t,q=map(np.asarray,zip(*dense))
    blend=_blend(t,q)
    # Re-check the exact same cubic extrema, with no reduction in move durations.
    final=_cubic_limits(t,blend)
    hold_guard.require(p for _, p in final)
    return _base_runs(final) if merge_base else final



