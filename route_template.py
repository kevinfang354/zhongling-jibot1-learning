"""Shift one hand-taught joint route to another board cell.

The four-point calibration maps board coordinates to gripper-tip positions and
tool pitch.  A taught route is replayed in its own cell unchanged; for another
cell every waypoint is moved by the calibration delta and solved with a seeded
numerical IK, so the taught approach shape is preserved without relying on the
firmware IK's narrow joint window.
"""

import math

import numpy as np
import hold_guard

from validate_model import firmware_angles, firmware_tip

DEFAULT_SPEED = 1.5
STANDOFF_MM = 45.0
MAX_SOLVE_MM = 2.0
MAX_SOLVE_PITCH = 6.0
MAX_JOINT_STEP = 105


def _pose(pulses):
    """Tip xyz and world tool pitch for four arm pulses."""
    base, shoulder, elbow, wrist = (math.radians(value) for value in firmware_angles(pulses))
    return np.asarray(firmware_tip(pulses), dtype=np.float64), math.degrees(shoulder - elbow + wrist)


def _residual(q, target):
    xyz, pitch = _pose(q)
    return np.array([target[0] - xyz[0], target[1] - xyz[1],
                     target[2] - xyz[2], target[3] - pitch])


def solve_pose(seed, target_xyz, target_pitch, iterations=30):
    """Solve four arm pulses for tip xyz + pitch, seeded at the taught pose."""
    q = np.asarray(seed[:4], dtype=np.float64)
    target = np.asarray([*target_xyz, target_pitch], dtype=np.float64)
    best_q, best = q.copy(), _residual(q, target)
    best_cost = np.linalg.norm(best[:3]) + abs(best[3])
    for _ in range(iterations):
        error = _residual(q, target)
        if np.linalg.norm(error[:3]) <= 0.25 and abs(error[3]) <= 0.25:
            break
        current_xyz, current_pitch = _pose(q)
        jac = np.zeros((4, 4))
        for column in range(4):
            probe = np.zeros(4)
            probe[column] = 0.5
            xyz, pitch = _pose(q + probe)
            jac[:, column] = [
                (xyz[0] - current_xyz[0]) / 0.5, (xyz[1] - current_xyz[1]) / 0.5,
                (xyz[2] - current_xyz[2]) / 0.5, (pitch - current_pitch) / 0.5,
            ]
        delta = np.linalg.solve(jac.T @ jac + 1e-2 * np.eye(4), jac.T @ error)
        delta = np.clip(delta, -40, 40)
        q = np.clip(q + delta, 500, 2500)
        if np.max(np.abs(delta)) < 0.05:
            break
        trial = _residual(q, target)
        cost = np.linalg.norm(trial[:3]) + abs(trial[3])
        if cost < best_cost:
            best_q, best, best_cost = q.copy(), trial, cost
    return [int(round(value)) for value in best_q], float(np.linalg.norm(best[:3])), float(abs(best[3]))


def _cell_from_key(key):
    return key.split("/", 1)[1] if "/" in key else key


def _routes_for(routes, board):
    prefix = f"{board.columns}x{board.rows}/"
    return {_cell_from_key(key): points for key, points in routes.items() if key.startswith(prefix)}


def _solve_route(points, template_grid, target_grid, sparse, board, speed):
    template = sparse.predict(board, template_grid)
    target = sparse.predict(board, target_grid)
    dxyz = np.subtract(target["pick"], template["pick"])
    dpitch = target["pitch"] - template["pitch"]
    # Apply a bounded horizontal correction only during the approach. Never
    # lower the trajectory to force the residual to zero. Leave the start intact.
    end = _pose(points[-1][1])[0]
    correction = np.asarray(template["pick"]) - end
    correction[2] = 0.0
    raw_error = float(np.linalg.norm(np.asarray(template["pick"])-end))
    if raw_error>15 or np.linalg.norm(correction)>12:
        raise ValueError(f"原路线终点偏差 {raw_error:.1f} mm，请重教。")
    count = len(points)
    waypoints = []
    worst_mm = worst_pitch = 0.0
    for index, (_, pulses) in enumerate(points):
        xyz, pitch = _pose(pulses)
        u = max(0.,min(1.,1.-float(np.linalg.norm(xyz-end))/90.))
        u = min(u, index/max(1,count*.2))
        wanted_xyz = xyz + dxyz + u*u*(3.-2.*u)*correction
        wanted_pitch = pitch + dpitch * (index / (count - 1) if count > 1 else 1.0)
        solved, error, pitch_error = solve_pose(pulses, wanted_xyz, wanted_pitch)
        worst_mm = max(worst_mm, error)
        worst_pitch = max(worst_pitch, pitch_error)
        waypoints.append({
            "t": int(points[index][0]), "pulses": solved + [int(pulses[4])],
            "xyz": wanted_xyz.tolist(), "pitch": float(wanted_pitch),
            "error": error, "pitch_error": pitch_error,
        })
    # A translated segment can need more joint travel than the taught one.
    for _ in range(3):
        merged = []
        inserted = False
        for index, point in enumerate(waypoints):
            if index:
                previous = waypoints[index - 1]
                gap = max(abs(a - b) for a, b in zip(previous["pulses"][:5], point["pulses"][:5]))
                if gap > MAX_JOINT_STEP:
                    middle = {
                        "t": (previous["t"] + point["t"]) // 2,
                        "xyz": ((np.asarray(previous["xyz"]) + np.asarray(point["xyz"])) / 2).tolist(),
                        "pitch": (previous["pitch"] + point["pitch"]) / 2,
                    }
                    solved, error, pitch_error = solve_pose(
                        previous["pulses"], middle["xyz"], middle["pitch"])
                    worst_mm = max(worst_mm, error)
                    worst_pitch = max(worst_pitch, pitch_error)
                    merged.append({
                        "t": middle["t"], "pulses": solved + [previous["pulses"][4]],
                        "xyz": middle["xyz"], "pitch": middle["pitch"],
                        "error": error, "pitch_error": pitch_error,
                    })
                    inserted = True
            merged.append(point)
        waypoints = merged
        if not inserted:
            break
    if worst_mm > MAX_SOLVE_MM or worst_pitch > MAX_SOLVE_PITCH:
        raise ValueError(
            f"平移后的路线求解误差 {worst_mm:.1f} mm、俯角 {worst_pitch:.1f}°，"
            "超出可接受范围。请换一个模板路线或把目标移近标定区中心。")
    worst_step = max(
        (max(abs(a - b) for a, b in zip(previous["pulses"][:5], point["pulses"][:5]))
         for previous, point in zip(waypoints, waypoints[1:])), default=0)
    if worst_step > MAX_JOINT_STEP:
        raise ValueError(
            f"平移后的路线相邻路点关节变化 {worst_step} P，过大，停止生成动作。"
            "请换一个模板路线或把目标移近模板格。")
    tips = [np.asarray(_pose(point["pulses"])[0]) for point in waypoints]
    final = tips[-1]
    pregrasp = 0
    for index, tip in enumerate(tips):
        if float(np.linalg.norm(tip - final)) >= STANDOFF_MM and tip[2] >= final[2]+15:
            pregrasp = index
    for point in waypoints:
        point["t"] = int(round(point["t"] * speed))
        point.pop("error", None)
        point.pop("pitch_error", None)
    if len(waypoints) > 1:
        for index in range(1, len(waypoints)):
            waypoints[index]["t"] = max(waypoints[index]["t"], waypoints[index - 1]["t"] + 20)
    return {
        "points": waypoints,
        "raw_error_mm":round(raw_error,1),
        "xy_adjust":[round(float(v),1) for v in correction[:2]],
        "pregrasp": pregrasp,
        "standoff_mm": round(float(np.linalg.norm(tips[pregrasp] - final)), 1),
        "start": waypoints[0]["pulses"],
        "delta": [round(float(value), 1) for value in dxyz],
        "pitch_delta": round(float(dpitch), 1),
        "pick": [round(float(value), 1) for value in tips[-1]],
        "pitch": round(float(_pose(waypoints[-1]["pulses"])[1]), 1),
        "calibration_pick": [round(float(value), 1) for value in target["pick"]],
        "duration_ms": waypoints[-1]["t"],
        "hover_ms": waypoints[pregrasp]["t"],
        "max_error_mm": round(worst_mm, 2),
        "max_pitch_error": round(worst_pitch, 2),
        "score": max(worst_mm / MAX_SOLVE_MM, worst_pitch / MAX_SOLVE_PITCH),
    }


def _route_speed(points):
    # Long hand-drags are already slow; replaying them at 1.5x would make the
    # return trip several minutes.  Keep short routes at the safety margin.
    return 1.0 if points and points[-1][0] > 25000 else DEFAULT_SPEED


def route_audit(points, reference):
    """A demonstrated return leg must never become the closing point."""
    distances = [math.dist(_pose(p)[0], reference) for _,p in points]
    nearest = int(np.argmin(distances))
    retreat = distances[-1] - distances[nearest]
    # A large retreat is diagnostic only, never silently approve the nearest pose.
    return {"raw_end_mm": round(distances[-1], 1), "closest_mm": round(distances[nearest], 1),
            "closest_index": nearest, "closest_s": round(points[nearest][0]/1000, 2),
            "retreat": retreat > 20.0 and distances[-1] > 25.0}


def choose_plan(routes, board, sparse, target_cell, target_grid, template=None):
    """Choose among reachable approaches using actual terminal errors, not IK alone."""
    available = _routes_for(routes, board)
    if not available:
        raise ValueError("还没有示范路线。请先选一格教一条路线。")
    if template:
        name = _cell_from_key(str(template))
        if name not in available:
            raise ValueError(f"{name} 还没有示范路线。")
        available = {name:available[name]}
    plans, failures = [], []
    for cell, points in available.items():
        try:
            grid = _cell_grid(cell)
            baseline = sparse.predict(board,grid)
            ref = sparse.points.get(cell,{}).get("xyz",baseline["pick"])
            audit = route_audit(points,ref)
            if audit["retreat"]:
                raise ValueError(f"录制含回撤，终点偏离 {audit['raw_end_mm']} mm。"
                                 f"最近帧在 {audit['closest_s']} 秒，请标记夹取点后重新保存路线。")
            plan = _solve_route(points,grid,target_grid,sparse,board,_route_speed(points))
            hold_guard.require(p["pulses"] for p in plan["points"])
            end, pitch = _pose(plan["points"][-1]["pulses"])
            target = sparse.predict(board,target_grid)
            dist = math.dist(end,target["pick"])
            angle = abs(pitch-target["pitch"])
            lift = plan["points"][plan["pregrasp"]]["xyz"][2]-end[2]
            if dist>12 or angle>20 or plan["standoff_mm"]<STANDOFF_MM or lift<15:
                raise ValueError(f"终点偏差 {dist:.1f} mm、俯角差 {angle:.1f}°、预抓取高差 {lift:.1f} mm，请重教。")
            plan.update(template_cell=cell,target_cell=target_cell,terminal_mm=round(dist,1),
                        terminal_deg=round(angle,1),vertical_mm=round(float(lift),1))
            cost=dist/15 + angle/20 + .2*plan["score"] + .08*math.dist(grid,target_grid)
            plans.append((cost,plan))
        except ValueError as exc:
            failures.append(f"{cell}：{exc}")
    if not plans:
        raise ValueError("没有通过检查的模板。" + "；".join(failures[:3]))
    best=min(plans,key=lambda item:item[0])[1]
    best["excluded"]=failures
    return best


def _cell_grid(cell):
    return [ord(cell[0].upper()) - ord("A") + 0.5, int(cell[1:]) - 0.5]
