"""Fit a tabletop mapping from four recorded, read-only grasp poses.

The four poses each hold a block at a cell centre.  Their gripper-tip positions
are fitted as an affine map from board coordinates, and their tool pitch is
fitted as a pitch plane.  A saved fit turns a camera-detected position into the
grasp pose that the taught route template is then shifted to.
"""

import json
import math
from datetime import datetime
from itertools import combinations
from re import fullmatch

import cv2
import numpy as np

from validate_model import BASE_HEIGHT, FOREARM, TOOL, UPPER_ARM, firmware_angles, firmware_tip

CHECK_MM = 8.0            # largest accepted residual of the four-point affine fit
CHECK_PITCH = 5.0         # largest accepted pitch-plane residual, degrees
CHECK_LOO_MM = 12.0       # leave-one-out prediction; catches one bad corner
CHECK_LOO_PITCH = 8.0
SPREAD_WARN_MM = 18.0     # grips at very different depths are still fitted, but warn
SPREAD_WARN_PITCH = 45.0


def tool_pitch(pose):
    _, shoulder, elbow, wrist = firmware_angles(pose)
    return shoulder - elbow + wrist


def arm_pose(xyz, pitch, roll):
    """Firmware-model IK for a downward tool.

    Kept for diagnostics.  Taught-route replay uses a seeded numerical solve in
    ``route_template`` because the hand-taught approach poses can sit outside
    this closed-form model's joint-angle window.
    """
    x, y, z = xyz
    if y < 35 or z < 0:
        raise ValueError("预测点超出本工具前方工作区。")
    yaw = math.atan2(x, y)
    alpha = math.radians(pitch)
    radius = math.hypot(x, y) - TOOL * math.cos(alpha)
    height = z - BASE_HEIGHT - TOOL * math.sin(alpha)
    cos_elbow = (radius**2 + height**2 - UPPER_ARM**2 - FOREARM**2) / (2 * UPPER_ARM * FOREARM)
    if not -0.999 <= cos_elbow <= 0.999:
        raise ValueError("目标在示教俯角下不可达。")
    elbow = math.acos(cos_elbow)
    shoulder = math.atan2(height, radius) + math.atan2(
        FOREARM * math.sin(elbow), UPPER_ARM + FOREARM * math.cos(elbow))
    wrist = alpha - shoulder + elbow
    yaw, shoulder, elbow, wrist = map(math.degrees, (yaw, shoulder, elbow, wrist))
    if not (0 <= shoulder <= 180 and 0 <= elbow <= 135 and -90 <= wrist <= 90):
        raise ValueError("目标超出固件关节角范围。")
    p = 2000 / 270
    return [round(1500 - yaw * p), round(1500 + (shoulder - 90) * p),
            round(1500 + elbow * p), round(1500 + wrist * p), roll]


class SparseBoard:
    def __init__(self, path):
        self.path = path
        try:
            saved = json.loads(path.read_text(encoding="utf-8"))
            self.points = saved.get("points", {})
            self.dimensions = saved.get("dimensions")
            if not isinstance(self.points, dict) or len(self.points) > 4:
                raise ValueError("无效标定")
            confirmed_at = saved.get("confirmed_at")
            self.confirmed_at = confirmed_at if len(self.points) == 4 and isinstance(confirmed_at, str) else None
        except (OSError, ValueError, AttributeError):
            self.points, self.dimensions = {}, None
            self.confirmed_at = None

    def _save(self, points, dimensions, confirmed_at=None):
        temp = self.path.with_suffix(".tmp")
        temp.write_text(json.dumps({
            "points": points, "dimensions": dimensions, "confirmed_at": confirmed_at,
        }), encoding="utf-8")
        temp.replace(self.path)
        self.points, self.dimensions = points, dimensions
        self.confirmed_at = confirmed_at

    def clear(self):
        self._save({}, None)

    def record(self, board, cell, pose):
        match = fullmatch(r"([A-P])([1-9][0-9]?)", cell)
        if match is None:
            raise ValueError("请输入棋盘格号，例如 D4。")
        board.cell_center(cell)
        dimensions = [board.columns, board.rows]
        if self.dimensions is not None and self.dimensions != dimensions:
            raise ValueError("棋盘格数变了，请清空旧标定再采集。")
        if len(self.points) == 4 and cell not in self.points:
            raise ValueError("已记录 4 点。可点同一格重采，或清空后重新标定。")
        pitch = tool_pitch(pose)
        if not -135 <= pitch <= -25:
            raise ValueError("请让夹爪朝向桌面，并保持各点夹爪俯角相近。")
        xyz = firmware_tip(pose)
        for other, point in self.points.items():
            if other != cell and math.dist(xyz[:2], point["xyz"][:2]) < 8:
                raise ValueError(f"夹爪位置与 {other} 几乎重合。请先把夹爪移到 {cell}，再记录。")
        points = {**self.points, cell: {
            "grid": [ord(match[1]) - ord("A") + 0.5, int(match[2]) - 0.5],
            "xyz": xyz, "pitch": pitch, "roll": pose[4], "pulses": list(pose[:5]),
            "saved_at": datetime.now().astimezone().isoformat(timespec="seconds"),
        }}
        self._save(points, dimensions)

    def status(self, board):
        out = {"cells": list(self.points), "passed": False, "error": None, "pitch_error": None,
               "reason": "", "samples": self.points, "issues": [], "retake": [],
               "residuals": {}, "confirmed_at": self.confirmed_at}
        if not self.points:
            return out
        if board is None or self.dimensions != [board.columns, board.rows]:
            out["reason"] = "请登记对应棋盘。"
            return out
        out["issues"], retake = self._geometry_issues()
        if len(self.points) < 4:
            out["retake"] = [cell for cell in self.points if cell in retake]
            out["reason"] = f"还需采 {4 - len(self.points)} 个点。"
            return out
        try:
            fit = self._fit()
        except ValueError as failure:
            out["reason"] = str(failure)
            out["retake"] = [cell for cell in self.points if cell in retake]
            return out
        out["error"] = round(fit["error"], 1)
        out["pitch_error"] = round(fit["pitch_error"], 1)
        out["residuals"] = {
            cell: {"mm": round(values[0], 1), "pitch": round(values[1], 1),
                   "loo": round(fit["loo"][cell], 1), "loo_pitch": round(fit["loo_pitch"][cell], 1)}
            for cell, values in fit["residuals"].items()
        }
        bad = [cell for cell, values in fit["residuals"].items()
               if values[0] > CHECK_MM or values[1] > CHECK_PITCH
               or fit["loo"][cell] > CHECK_LOO_MM or fit["loo_pitch"][cell] > CHECK_LOO_PITCH]
        out["retake"] = [cell for cell in self.points if cell in bad or cell in retake]
        if bad:
            out["reason"] = (f"四点拟合残差 {out['error']} mm、俯角 {out['pitch_error']}°，"
                             f"留一预测最大 {max(fit['loo'].values()):.1f} mm；"
                             f"请重采 {'、'.join(bad)}。")
        else:
            out["passed"] = True
        return out

    def confirm(self, board):
        status = self.status(board)
        if len(self.points) != 4:
            raise ValueError("请先采集 4 个格子。")
        if not status["passed"]:
            raise ValueError(status["reason"] or "四点拟合未通过，请按提示重采。")
        self._save(self.points, self.dimensions, datetime.now().astimezone().isoformat(timespec="seconds"))

    def _geometry_issues(self):
        issues = []
        retake = set()
        for (a, first), (b, second) in combinations(self.points.items(), 2):
            if math.dist(first["xyz"][:2], second["xyz"][:2]) < 8:
                issues.append(f"{a} 与 {b} 的位置几乎重合，请核对并重采。")
                retake.update((a, b))
        z = [point["xyz"][2] for point in self.points.values()]
        pitches = [point["pitch"] for point in self.points.values()]
        spread_z = max(z) - min(z)
        spread_pitch = max(pitches) - min(pitches)
        if spread_z > SPREAD_WARN_MM or spread_pitch > SPREAD_WARN_PITCH:
            issues.append(
                f"四点高度跨度 {spread_z:.1f} mm、俯角跨度 {spread_pitch:.1f}°。"
                "系统会拟合高度和俯角，仍可保存；只有明显没夹到方块时才需要重采。")
        return issues, retake

    def _fit(self):
        items = list(self.points.items())
        if len(items) != 4:
            raise ValueError("需要 4 个已记录格。")
        cells = [cell for cell, _ in items]
        grid = np.asarray([point["grid"] for _, point in items], dtype=np.float64)
        xyz = np.asarray([point["xyz"] for _, point in items], dtype=np.float64)
        pitch = np.asarray([point["pitch"] for _, point in items], dtype=np.float64)
        roll = np.asarray([int(point["roll"]) for _, point in items], dtype=np.int32)
        if not (np.isfinite(grid).all() and np.isfinite(xyz).all() and np.isfinite(pitch).all()):
            raise ValueError("标定点格式有误，请清空后重采。")
        if any(math.dist(a[:2], b[:2]) < 8 for a, b in combinations(xyz, 2)):
            raise ValueError("有不同格子记录了几乎相同的夹爪位置。重采后再用。")
        triangle = grid[:3]
        span = np.max(np.linalg.norm(triangle[:, None] - triangle, axis=-1))
        area = abs(np.linalg.det(np.stack((triangle[1] - triangle[0], triangle[2] - triangle[0]))))
        hull = cv2.convexHull(np.float32(grid))
        if span < 3 or area < max(3, 0.20 * span**2) or len(hull) != 4:
            raise ValueError("请选四个分散的格子形成四边形，前 3 个不可近似成直线。")
        design = np.column_stack([grid, np.ones(4)])
        matrix = np.linalg.lstsq(design, xyz, rcond=None)[0]
        pitch_coef = np.linalg.lstsq(design, pitch, rcond=None)[0]
        scale = np.linalg.svd(matrix[:2, :2], compute_uv=False)
        if not 2 <= scale[-1] <= scale[0] <= 100 or scale[0] / scale[-1] > 2:
            raise ValueError("拟合出的格距或棋盘比例异常，请核对格号和夹尖位置。")
        residuals = {}
        loo, loo_pitch = {}, {}
        for index, cell in enumerate(cells):
            offset = design[index] @ matrix - xyz[index]
            residuals[cell] = [float(np.linalg.norm(offset)),
                               float(abs(design[index] @ pitch_coef - pitch[index]))]
            others = [other for other in range(4) if other != index]
            held = np.linalg.solve(design[others], xyz[others])
            loo[cell] = float(np.linalg.norm(design[index] @ held - xyz[index]))
            held_pitch = np.linalg.solve(design[others], pitch[others])
            loo_pitch[cell] = float(abs(design[index] @ held_pitch - pitch[index]))
        return {
            "cells": cells, "matrix": matrix, "pitch": pitch_coef,
            "roll": int(np.median(roll)), "hull": hull,
            "residuals": residuals, "loo": loo, "loo_pitch": loo_pitch,
            "error": max(value[0] for value in residuals.values()),
            "pitch_error": max(value[1] for value in residuals.values()),
        }

    def area_margin(self, grid):
        """Signed distance from the four-cell area, in board cells (negative outside)."""
        try:
            fit = self._fit()
        except ValueError:
            return None
        return float(cv2.pointPolygonTest(fit["hull"], tuple(map(float, grid)), True))

    def predict(self, board, grid):
        if board is None or self.dimensions != [board.columns, board.rows]:
            raise ValueError("请先登记与标定对应的棋盘。")
        fit = self._fit()
        if (fit["error"] > CHECK_MM or fit["pitch_error"] > CHECK_PITCH
                or max(fit["loo"].values()) > CHECK_LOO_MM
                or max(fit["loo_pitch"].values()) > CHECK_LOO_PITCH):
            raise ValueError("四点拟合残差过大，请重采标定点。")
        if not self.confirmed_at:
            raise ValueError("请先点「保存四点标定」，再定位。")
        # The four calibration points are cell centres, while the operator sees
        # the four whole cells outlined on the camera.  Allow half a cell past
        # the centre quad so the whole outlined cell is usable.
        margin = cv2.pointPolygonTest(fit["hull"], tuple(map(float, grid)), True)
        if margin < -0.55:
            raise ValueError("目标超出四点标定区半格以上，请把方块放进黄色虚线区域。")
        design = np.array([grid[0], grid[1], 1.0])
        return {
            "pick": (design @ fit["matrix"]).tolist(),
            "pitch": float(design @ fit["pitch"]),
            "roll": fit["roll"],
            "grid": [float(grid[0]), float(grid[1])],
        }
