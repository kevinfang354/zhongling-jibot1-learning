"""不依赖相机、设备或图像库的定格帧状态与预览约束。"""
from math import dist, hypot, isfinite


class SnapshotState:
    def __init__(self):
        self.reference = None
        self.pending = None

    def match(self, shot):
        ref = self.reference
        if ref and all(ref[k] == shot[k] for k in ("track", "session", "size")):
            return ref

    def validate(self, token, now, session, cal, track, vertices):
        if not self.pending:
            raise ValueError("请先采集一帧。")
        at, shot = self.pending
        if token != shot["token"]:
            raise ValueError("定格帧令牌不符。")
        if (not 0 <= now-at <= 90 or session != shot["session"] or cal != shot["cal"]
                or track != shot["track"] or len(vertices) != 4
                or not all(dist(a,b) <= 2 for a,b in zip(vertices, shot["vertices"]))):
            self.pending = None
            raise ValueError("定格帧已过期或场景变化，请重新采集。")
        return shot


def within_limits(dq, achieved):
    return (len(dq) == 4 and len(achieved) == 3
            and all(isfinite(x) for x in (*dq, *achieved))
            and 0 < max(map(abs, dq)) <= 8 and abs(achieved[2]) <= .5
            and hypot(*achieved[:2]) <= 3)
