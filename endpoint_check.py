"""Read-only, stationary visual/encoder comparison. No serial or motion API."""
import base64
import hashlib
import json
import math
import secrets
import threading
import time

import cv2
import numpy as np

import jibot_lab  # expose shared chessboard module
from board_recovery import check_board
from route_template import solve_pose
from sparse_board import tool_pitch
from validate_model import firmware_tip


def fingerprint(points):
    return hashlib.sha256(json.dumps(points, separators=(',', ':')).encode()).hexdigest()


def pair_geometry(points, size):
    pts = np.asarray(points, dtype=float)
    if (pts.shape != (2, 2) or not np.isfinite(pts).all() or np.any(pts < 0)
            or np.any(pts >= size) or not 9 <= math.dist(*pts) <= 140):
        raise ValueError("请点选两个分开的指尖标记，间距须在 9～140 像素之间。")
    return pts.mean(axis=0), pts[1]-pts[0]


def pink_pair(image, board):
    # Two neon pink dots on the fingers, not the rectangular pink shoulder cover.
    mask = cv2.inRange(cv2.cvtColor(image, cv2.COLOR_BGR2HSV), (142,105,110), (173,255,255))
    region = np.zeros_like(mask)
    cv2.fillConvexPoly(region, np.rint(board.vertices).astype(np.int32), 255)
    contours = cv2.findContours(mask & region, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    dots = []
    for contour in contours:
        area = cv2.contourArea(contour)
        (x,y),r = cv2.minEnclosingCircle(contour)
        if 9 <= area <= 260 and area > .57 * math.pi*r*r:
            dots.append((x,y,area))
    if len(dots) != 2 or max(p[2] for p in dots) > 2*min(p[2] for p in dots):
        return None
    pts = np.array(sorted(dots))[:,:2]
    if 9 <= math.dist(*pts) <= 140:
        return pts


def stable_pair(frames, board):
    pairs = [pink_pair(im, board) for im in frames]
    if any(p is None for p in pairs):
        return None
    for j,p in enumerate(pairs):
        if np.linalg.norm(p[::-1]-pairs[0]) < np.linalg.norm(p-pairs[0]):
            pairs[j] = p[::-1]
    average = np.median(pairs, axis=0)
    if np.max(np.linalg.norm(pairs-average, axis=2)) <= 1.6:
        return average.tolist()


def stationary(samples, frames):
    """Every axis must have two distinct real reads bracketing the selected image."""
    usable = []
    for i in range(6):
        row = sorted(samples[i].items())
        if len(row) < 2 or row[-1][0]-row[0][0] < .25:
            raise ValueError(f"{i:03d} 新鲜回读不足，请等停稳再试。")
        values = [p for _,p in row]
        if min(values)<500 or max(values)>2500 or max(values)-min(values)> (6 if i==5 else 4):
            raise ValueError(f"{i:03d} 读数不稳或超限，本次不比较。")
        usable.append(row)
    def skew(t):
        return max(min(abs(t-at) for at,_ in row) for row in usable)
    candidates = [t for t in frames if all(row[0][0]<=t<=row[-1][0] for row in usable)]
    if len(candidates)<3 or max(candidates)-min(candidates)<.12:
        raise ValueError("缺少与六轴回读时间重叠的相机帧，请重试。")
    t = min(candidates,key=lambda k:(skew(k),abs(k-(min(candidates)+max(candidates))/2)))
    if skew(t)>.16:
        raise ValueError("视频与舵机时间差大于 160 ms，请重试。")
    return t, round(skew(t)*1000), [int(np.median([v for _,v in row])) for row in usable], [
        frames[candidates[0]],frames[min(candidates,key=lambda k:abs(k-(min(candidates)+max(candidates))/2))],frames[candidates[-1]]]


def project(board, pixel):
    return cv2.perspectiveTransform(np.float64([[pixel]]),board.image_to_grid)[0,0]


def preview(q, xy):
    """Damped, bounded model preview. Never feed this result to the controller."""
    tip = np.array(firmware_tip(q))
    pitch = tool_pitch(q)
    for fraction in (.35,.20,.10):
        step = -xy*min(fraction, 3/np.linalg.norm(xy))
        target = tip.copy()
        target[:2] += step
        solved, _, _ = solve_pose(q, target, pitch)
        dq = np.subtract(solved, q[:4])
        achieved = np.subtract(firmware_tip(solved), tip)
        if (np.max(abs(dq))<=8 and np.max(abs(dq))>0 and abs(achieved[2])<=.5
                and np.linalg.norm(achieved[:2]-step)<.65 and np.linalg.norm(achieved[:2])<=3
                and abs(tool_pitch(solved)-pitch)<.35 and np.linalg.norm(xy+achieved[:2])<np.linalg.norm(xy)):
            return dict(delta_p=dq.tolist()+[0,0], model_step=achieved.round(2).tolist())
    return None


def compare(ref, sample, board, sparse, confirmed):
    if ref["track"]!=sample["track"] or ref["session"]!=sample["session"]:
        raise ValueError("轨迹、端口或相机会话变化，请重新记录示教参考。")
    if np.max(np.linalg.norm(np.subtract(ref["vertices"],sample["vertices"]),axis=1))>2:
        raise ValueError("棋盘相对相机发生位移，请重建参考。")
    a,da = pair_geometry(ref["dots"], ref["size"])
    b,db = pair_geometry(sample["dots"], sample["size"])
    q0, q = ref["p"], sample["p"]
    # Report raw taught error separately from the difference between the two observations.
    delta = np.subtract(firmware_tip(q),firmware_tip(q0))
    actual = np.subtract(firmware_tip(q),firmware_tip(sample["taught"]))
    result = dict(px=(b-a).round(2).tolist(), relative_fk=delta.round(2).tolist(),
                  taught_fk=actual.round(2).tolist(), errors=np.subtract(q,sample["taught"]).tolist(),
                  preview=None, vision_xy=None)
    def hold(reason):
        return dict(result,reason=reason)
    if not sample.get("complete") or sample["complete"]<=ref["taken"]:
        return hold("未检测到参考之后完整的同轨迹复现。仅显示两次静态差异。")
    if ref["auto"]!=sample["auto"]:
        return hold("两次标记方式不同。请用同一种方式重测。")
    if abs(da@db)/(np.linalg.norm(da)*np.linalg.norm(db)) < math.cos(math.radians(6)) or abs(
            np.linalg.norm(db)/np.linalg.norm(da)-1)>.12 or abs(q[5]-q0[5])>20:
        return hold("指尖间距、方向或开合变化大，先核对夹爪姿态。")
    if abs(delta[2])>4 or abs(tool_pitch(q)-tool_pitch(q0))>2 or abs(q[4]-q0[4])>14:
        return hold("高度或腕角差异大，顶视图有视差。仅报告像素与模型误差。")
    if not confirmed or not ref["cal"] or ref["cal"]!=sample["cal"]:
        return hold("当前四点标定未核实或已变化，仅报告像素和模型偏差。")
    try:
        coords = [project(board,p) for p in (a,b)]
        if any(sparse.area_margin(p) is None or sparse.area_margin(p)<0 for p in coords):
            return hold("标记超出四点覆盖区，不外推。")
        pa,pb = [np.array(sparse.predict(board,p)["pick"][:2]) for p in coords]
    except (ValueError,TypeError,np.linalg.LinAlgError):
        return hold("四点定位拟合无效。")
    xy = pb-pa
    result["vision_xy"] = xy.round(2).tolist()
    if np.linalg.norm(b-a)<3 or np.linalg.norm(xy)<3:
        return hold("图像差异在死区内，不做微调。")
    if not ref["auto"]:
        return hold("手动标点用于测量，生成微调预览需要稳定的双粉点。")
    if np.linalg.norm(xy)>20 or np.linalg.norm(xy-delta[:2])>max(3,.4*np.linalg.norm(xy)) or (
            xy@delta[:2] < .8*np.linalg.norm(xy)*np.linalg.norm(delta[:2])) or np.linalg.norm(delta[:2])<2:
        return hold("视觉与模型不一致或偏差过大，先复核安装、标记和标定。")
    fused = .5*(xy+delta[:2])
    result["preview"] = preview(q,fused)
    return hold("两路方向一致，仅预览一次 XY 修正，未下发。" if result["preview"] else "没有满足约束的微调解。")


class EndpointCheck:
    def __init__(self):
        self.lock = threading.Lock()
        self.reference = None
        self.pending = None

    def context(self, bridge, vision):
        points = bridge.last_recording
        if len(points)<2 or len(points[-1][1])!=6:
            raise ValueError("请先完成普通拖动示教。")
        with vision.lock:
            if vision.busy or vision.simulation is not None or vision.route_record:
                raise ValueError("请先结束视觉任务。")
            if not vision.board or not vision.verified or vision.camera is None:
                raise ValueError("请打开顶视相机并露出棋盘，等待棋盘核对通过。")
            board = vision.board
            session = [vision.camera,vision.board_epoch,id(vision.thread),board.columns,board.rows]
            cal = fingerprint(vision.sparse.points) if vision.placement_ok and vision.sparse.confirmed_at else None
        state = bridge.state
        with state.lock:
            if (not state.connected or state.handshake!="AAA" or state.error or state.teaching
                    or state.record_active or state.playing or state.board_target is not None
                    or state.native_active or state.base_motion is not None or bridge.corrections
                    or bridge.vision_home_watch or bridge.playback is not None or bridge.commands
                    or time.monotonic()<bridge.fast_until):
                raise ValueError("需要连接真机并停稳，示教、运动和闭环修正期间不能采样。")
            session.append(state.port)
        return points,board,session,cal

    def capture(self,bridge,vision):
        self.pending=None
        points,board,session,cal = self.context(bridge,vision)
        start = time.monotonic()
        samples,frames = [{} for _ in range(6)],{}
        while time.monotonic()-start < 1.65:
            current,b,s,c = self.context(bridge,vision)
            if current is not points or b is not board or session!=s or cal!=c:
                raise ValueError("采样时工作区发生变化。")
            with bridge.state.lock:
                for i in range(6):
                    stamp=bridge.state.pulse_time[i]
                    if not bridge.state.ok[i]:
                        raise ValueError(f"{i:03d} 回读失败，请稍后重试。")
                    if stamp>=start:
                        samples[i][stamp]=bridge.state.pulses[i]
            with vision.lock:
                at,img,jpeg,_=vision.fresh_frame()
                if at>=start:
                    frames[at]=(img,jpeg)
            time.sleep(.025)
        t,skew,p,group=stationary(samples,frames)
        img,jpeg=frames[t]
        if not check_board(board,img):
            raise ValueError("所选帧棋盘被遮挡或移动。")
        auto=stable_pair([im for im,_ in group]+[img],board)
        taught=list(points[-1][1])
        errors=np.subtract(p,taught)
        near=bool(np.all(abs(errors)<=[12,12,12,15,12,18]) and math.dist(firmware_tip(p),firmware_tip(taught))<7)
        with bridge.state.lock:
            end=bridge.state.checked_end
        complete=end[0] if end and t>end[0] and max(abs(np.subtract(p,end[1])))<=8 else None
        shot=dict(track=fingerprint(points),count=len(points),session=session,cal=cal,vertices=np.asarray(board.vertices).tolist(),
                  taken=t,complete=complete,
                  size=list(img.shape[:2][::-1]),p=p,taught=taught,skew=skew,dots=auto,near=near,
                  token=secrets.token_hex(12),time=time.strftime("%H:%M:%S"))
        self.pending=(time.monotonic(),shot)
        return dict(shot,image=base64.b64encode(jpeg).decode(),ref=self.match(shot))

    def match(self,shot):
        r=self.reference
        if r and all(r[k]==shot[k] for k in ("track","session","size")):
            return r

    def handle(self,bridge,vision,body):
        if not self.lock.acquire(False):
            raise ValueError("正在采集，请稍等。")
        try:
            action=body.get("action")
            if action=="capture":
                return self.capture(bridge,vision)
            if action not in ("reference","compare") or not self.pending:
                raise ValueError("请先采集一帧。")
            at,shot=self.pending
            points,board,session,cal=self.context(bridge,vision)
            if (body.get("token")!=shot["token"] or time.monotonic()-at>90 or session!=shot["session"]
                    or cal!=shot["cal"] or fingerprint(points)!=shot["track"]):
                raise ValueError("定格帧已过期或场景变化，请重新采集。")
            dots=body.get("dots")
            auto=dots is None and shot["dots"] is not None
            if auto:
                dots=shot["dots"]
            pair_geometry(dots,shot["size"])
            for pt in dots:
                if board.cell_at(*map(float,pt)) is None:
                    raise ValueError("两个指尖标记须在棋盘内。")
            item=dict(shot,dots=dots,auto=auto)
            if action=="reference":
                if not shot["near"]:
                    raise ValueError("与示教终点相差过大，不能作为参考。")
                self.reference=item
                answer={"ref":item}
            else:
                ref=self.match(item)
                if not ref:
                    raise ValueError("本次相机与轨迹尚无示教参考。")
                with vision.lock:
                    answer=compare(ref,item,board,vision.sparse,vision.placement_ok)
                answer["ref"]=ref
            self.pending=None
            return answer
        finally:
            self.lock.release()
