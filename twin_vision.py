"""Fixed-camera grid registration, four-point mapping and taught-route preview."""

import json
import math
import shutil
from board_recovery import check_board, recover_board
import threading
import time
from datetime import datetime
from pathlib import Path

import deepseek_advice
import hold_guard
import route_template
from sparse_board import SparseBoard

DELI_CAMERA = "Deli-1080P-Camera"
FRESH_SECONDS = 0.8
POSE_TOLERANCE = 18
PLAN_SECONDS = 300
HOVER_SECONDS = 180


def route_points(points):
    """Keep the measured arm path, excluding the independently driven jaw."""
    if not isinstance(points, list) or not 2 <= len(points) <= 601:
        raise ValueError("示教须包含一条完整路径，最长 60 秒。")
    clean = []
    for point in points:
        if not isinstance(point, list) or len(point) != 2:
            raise ValueError("示教路径格式错误。")
        t, pose = point
        if (type(t) is not int or not 0 <= t <= 60000
                or not isinstance(pose, list) or len(pose) not in (5, 6)
                or any(type(p) is not int or not 500 <= p <= 2500 for p in pose)):
            raise ValueError("示教时间或舵机位置超出范围。")
        if clean and (not 0 < t - clean[-1][0] <= 450
                      or max(abs(a - b) for a, b in zip(pose, clean[-1][1])) > 105):
            raise ValueError("路径存在回读空档或移动过快。请扶稳并缓慢重教。")
        clean.append([t, pose[:5]])
    if clean[0][0] != 0 or clean[-1][0] < 400 or max(
            abs(a - b) for a, b in zip(clean[0][1], clean[-1][1])) < 14:
        raise ValueError("起点和夹取姿态需明显不同，且示教至少 0.4 秒。")
    return clean


class VisionStation:
    def __init__(self, path):
        self.path = Path(path)
        self.lock = threading.RLock()
        self.thread = None
        self.stop_event = threading.Event()
        self.frame = None
        self.frame_id = 0
        self.camera = None
        self.message = "相机未打开"
        self.board = None
        self.board_size = None
        self.board_status = ""
        self.board_epoch = 0
        self.saved = self._load()
        self.sparse = SparseBoard(self.path.with_name("vision_sparse_calibration.json"))
        self.color = "黄色"
        self.target = None
        self.stable = 0
        self.task = ""
        self.busy = False
        self.anchor_result = None
        self.route_plan = None
        self.plan_seq = 0
        self.hover_mark = None
        self.route_record = False
        self.mark_ms = self.last_sample = None
        self.simulation = None
        self.anchors_here = set()
        self.placement_ok = False
        self.verified = False
        self.board_misses = 0
        self.auto_size = self.sparse.dimensions or [9,12]
        self.previous_board = self._load_board()
        try:
            bound=json.loads(self.path.with_name("vision_binding.json").read_text(encoding="utf-8"))
            self.saved_geometry,self.bound_time=bound["vertices"],bound["confirmed_at"]
        except (OSError,ValueError,KeyError,TypeError):
            self.saved_geometry,self.bound_time=None,None
        self.drift_px = None

    def _load(self):
        try:
            value = json.loads(self.path.read_text(encoding="utf-8"))
            return value if isinstance(value, dict) else {}
        except (OSError, ValueError):
            return {}

    def _clear_board(self):
        self.board = self.board_size = self.target = None
        self.board_status = ""
        self.stable = 0
        self.board_epoch += 1
        self.simulation = None
        self.verified = False
        self.drift_px = None
        self.board_misses = 0
        self.placement_ok = False
        self.anchors_here.clear()
        self.route_plan = None
        self.hover_mark = None

    def _board_file(self) -> Path:
        return self.path.with_name("vision_board.json")

    def _save_board(self) -> None:
        with self.lock:
            board = self.board
        if board is None:
            return
        value = {
            "columns": board.columns, "rows": board.rows,
            "vertices": [[float(x), float(y)] for x, y in board.vertices],
            "saved_at": datetime.now().astimezone().isoformat(timespec="seconds"),
        }
        try:
            temp = self._board_file().with_suffix(".tmp")
            temp.write_text(json.dumps(value, ensure_ascii=False), encoding="utf-8")
            temp.replace(self._board_file())
        except OSError as exc:
            self.board_status += f" · 角点未写入：{exc}"

    def _load_board(self):
        """Rebuild the last registered board so a restart does not lose it."""
        try:
            from chessboard import Chessboard
            value = json.loads(self._board_file().read_text(encoding="utf-8"))
            columns, rows = int(value["columns"]), int(value["rows"])
            vertices = tuple((float(x), float(y)) for x, y in value["vertices"])
            if len(vertices) != 4 or columns < 2 or rows < 2:
                return None
            cx = sum(x for x, _ in vertices) / 4.0
            cy = sum(y for _, y in vertices) / 4.0
            return Chessboard(columns, rows, vertices, (cx, cy))
        except (OSError, ValueError, KeyError, TypeError, ImportError):
            return None

    def _restore_board(self, board, img) -> bool:
        """Reuse the saved corners only if the live frame still matches them."""
        try:
            if not check_board(board,img):
                return False
        except (ValueError, OSError):
            return False
        with self.lock:
            if self.board is not None or self.stop_event.is_set():
                return False
            h, w = img.shape[:2]
            self.board, self.board_size = board, (w, h)
            self.verified = True
            self.board_status = f"已恢复上次登记 · {board.columns}×{board.rows}"
            return True

    def start(self, requested):
        with self.lock:
            if self.thread is not None and self.thread.is_alive():
                raise ValueError("当前相机正在运行，切换前请先关闭。")
            self.stop_event.clear()
            self.frame = None
            self._clear_board()
            self.message = "正在打开相机…"
            self.thread = threading.Thread(target=self._capture, args=(requested,), daemon=True)
            self.thread.start()

    def stop(self):
        self.stop_event.set()
        with self.lock:
            self.frame = self.camera = None
            self._clear_board()
            self.message = "相机已关闭"

    def _capture(self, requested):
        capture = None
        failure = "相机无画面。请关闭 Windows 相机或旧视觉上位机，再检查相机编号。"
        try:
            import cv2
            from dshow_devices import dshow_camera_index
            index = dshow_camera_index(DELI_CAMERA) if requested is None else requested
            capture = cv2.VideoCapture(index, cv2.CAP_DSHOW)
            capture.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            if requested is None and dshow_camera_index(DELI_CAMERA) != index:
                raise ValueError("得力相机编号变化，请重新打开。")
            if capture.isOpened():
                tick = 0
                saved_board = self._load_board()
                while not self.stop_event.is_set():
                    ok, img = capture.read()
                    if not ok:
                        break
                    if self.stop_event.is_set():
                        return
                    self._publish_frame(index, img, "得力 USB 相机" if requested is None else "USB 相机")
                    tick += 1
                    if tick < 15:
                        continue  # let exposure settle before accepting geometry
                    with self.lock:
                        dims, current = self.auto_size, self.board
                        idle = not self.busy and not self.route_record
                    if current is not None and tick % 10 == 0:
                        valid=check_board(current,img)
                        with self.lock:
                            if current is self.board:
                                self.verified=valid
                                self.board_misses=0 if valid else self.board_misses+1
                                if not valid and idle and not self.busy:
                                    self.clear_hover()
                        if not valid and idle and self.board_misses>=3 and tick%30==0:
                            try:
                                self.register(current.columns,current.rows,automatic=True)
                            except (ValueError,RuntimeError,OSError):
                                pass
                    elif current is None and idle and tick % 16 == 15:
                        if saved_board is not None and self._restore_board(saved_board,img):
                            saved_board=None
                            continue
                        try:
                            self.register(*dims, automatic=True)
                        except (ValueError, RuntimeError, OSError) as exc:
                            with self.lock:
                                if self.board is None:
                                    self.board_status=str(exc)
        except (ImportError, OSError, RuntimeError, ValueError) as error:
            failure = str(error)
        finally:
            if capture is not None:
                capture.release()
            with self.lock:
                self.frame = self.camera = None
                self._clear_board()
                if not self.stop_event.is_set():
                    self.message = failure

    def _publish_frame(self, index, img, camera_name="USB 相机"):
        import cv2
        from block_detection import find_blocks
        h, w = img.shape[:2]
        with self.lock:
            if self.board_size is not None and self.board_size != (w, h):
                self._clear_board()
            board, epoch, color = self.board, self.board_epoch, self.color
        region = {"roi":(0, 0, w, h), "min_area_fraction":0.0008} if board is None else {"polygon": board.vertices,
                                           "min_area_fraction": board.min_block_area_fraction}
        _, boxes = find_blocks(img, **region)
        matches = boxes[color]
        target = None
        if board is not None and len(matches) == 1:
            x, y, bw, bh = matches[0]
            u, v = x + bw / 2, y + bh / 2
            cell = board.cell_at(u, v)
            if cell is not None:
                cu, cv = board.cell_center(cell)
                # Measure the center error in board-grid units, independent of foreshortening.
                import numpy as np
                grid = cv2.perspectiveTransform(
                    np.float64([[[u, v], [cu, cv]]]), board.image_to_grid)[0]
                centered = bool(max(abs(grid[0] - grid[1])) <= 0.20)
                target = {"cell": cell, "center": [u, v], "centered": centered, "grid": grid[0].tolist()}
        ok, jpeg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 84])
        if ok:
            with self.lock:
                if self.stop_event.is_set():
                    return
                self.camera = index
                self.frame_id += 1
                self.frame = (time.monotonic(), img, jpeg.tobytes(), boxes)
                self.message = f"{camera_name} {index} · 实时"
                if epoch == self.board_epoch and color == self.color:
                    previous = self.target
                    if (target and previous and target["cell"] == previous["cell"]
                            and max(abs(a - b) for a, b in zip(target["center"], previous["center"])) <= 5):
                        self.stable += 1
                    else:
                        self.stable = 1 if target else 0
                    self.target = target
                    if self.route_plan and (len(matches)>1 or (target and self.stable>=4 and
                            (target["cell"]!=self.route_plan["cell"] or
                             max(abs(a-b) for a,b in zip(target["grid"],self.route_plan["grid"]))>.12))):
                        self.clear_hover()

    def fresh_frame(self):
        if self.frame is None or time.monotonic() - self.frame[0] > FRESH_SECONDS:
            raise ValueError("请先打开相机，等待实时画面。")
        return self.frame

    def register(self, columns, rows, pixels=None, automatic=False):
        from chessboard import Chessboard, board_size, detect_chessboard
        board_size(columns, rows)
        with self.lock:
            if self.busy:
                raise ValueError("请先结束当前视觉任务。")
            _, img, _, _ = self.fresh_frame()
            self.auto_size = [columns,rows]
            if automatic and self.board is not None and self.verified:
                return
            camera, epoch, reference = self.camera, self.board_epoch, self.board
        h, w = img.shape[:2]
        if pixels is None:
            matching = reference and (reference.columns, reference.rows) == (columns, rows)
            try:
                try:
                    board, count = recover_board(img,columns,rows)
                    status = f"{columns}×{rows} · {count}/{(columns-1)*(rows-1)} 个内角点通过拟合"
                except ValueError:
                    board = detect_chessboard(img, columns, rows, reference=reference if matching else None)
                    status = f"自动识别成功 · {columns}×{rows} 整盘"
                if not check_board(board,img):
                    raise ValueError("未通过整盘边界核对。请露出棋盘四边并核对格数。")
            except ValueError as error:
                if not matching or not check_board(reference,img):
                    with self.lock:
                        if camera == self.camera and epoch == self.board_epoch:
                            self.board_status = str(error)
                    raise
                board = reference
                status = f"角点部分遮挡 · 已用实时角点核对并保留 {columns}×{rows} 登记"
            if reference and not matching and check_board(reference,img):
                import cv2
                import numpy as np
                old, new = np.float32(reference.vertices), np.float32(board.vertices)
                new_area = cv2.contourArea(new)
                overlap, _ = cv2.intersectConvexConvex(old, new)
                if new_area < 0.90 * cv2.contourArea(old) and overlap > 0.80 * new_area:
                    raise ValueError(f"识别到的 {columns}×{rows} 只是已登记 "
                                     f"{reference.columns}×{reference.rows} 的局部，请核对横格和纵格。")
        else:
            import numpy as np
            corners = np.asarray(pixels, dtype=np.float64)
            if corners.shape != (4, 2):
                raise ValueError("请依次点选左上、右上、右下、左下。")
            board = Chessboard.from_clicks(columns, rows, [*corners, corners.mean(axis=0)], (w, h))
            status = f"已手动登记 {columns}×{rows} 棋盘"
        with self.lock:
            if self.busy or camera != self.camera or epoch != self.board_epoch:
                raise ValueError("相机或棋盘状态已变化，请重试。")
            if not check_board(board,self.fresh_frame()[1]):
                raise ValueError("可见角点不足或画面变化，请露出棋盘四边后重试。")
            if board is not self.board:
                if self.board is None or self.shift(board,self.board)>3:
                    self._clear_board()
                    self.board, self.board_size = board, (w, h)
            self.clear_hover()
            self.verified=True
            self.board_misses=0
            self.drift_px=self.shift(board,self.previous_board) if self.previous_board else None
            self.board_status = status
        if not automatic:
            self._save_board()

    @staticmethod
    def shift(a,b):
        if (a.columns,a.rows)!=(b.columns,b.rows):
            return float("inf")
        return round(max(math.dist(x,y) for x,y in zip(a.vertices,b.vertices)),1)

    def confirm_placement(self):
        if not self.board or not check_board(self.board,self.fresh_frame()[1]):
            raise ValueError("请先恢复棋盘画面。")
        if len(self.anchors_here)!=4 or self.anchors_here != set(self.sparse.points):
            raise ValueError("位置尚未核实，请在本次登记下重新采齐四点。")
        self.placement_ok=False
        self.sparse.confirm(self.board)
        self.saved_geometry = [list(x) for x in self.board.vertices]
        binding=self.path.with_name("vision_binding.json")
        temp=binding.with_suffix(".tmp")
        temp.write_text(json.dumps({"vertices":self.saved_geometry,"confirmed_at":self.sparse.confirmed_at}),encoding="utf-8")
        temp.replace(binding)
        self.bound_time=self.sparse.confirmed_at
        self._save_board()
        self.placement_ok=True
        self.clear_hover()

    def can_reuse(self):
        try:
            return bool(self.board and self.verified and self.bound_time and
                self.bound_time==self.sparse.confirmed_at and self.sparse.dimensions==[self.board.columns,self.board.rows]
                and len(self.saved_geometry)==4 and all(math.dist(x,y)<=3 for x,y in zip(
                    self.saved_geometry,self.board.vertices)))
        except (TypeError,ValueError):
            return False

    def require_placement(self):
        if not self.placement_ok or not self.sparse.confirmed_at:
            raise ValueError("当前棋盘与底座的相对位置未核实，仅可仿真。请重采四点并保存。")
        if not self.verified or not check_board(self.board,self.fresh_frame()[1]):
            raise ValueError("棋盘角点无法核对，请检查遮挡或相机位置。")

    def mark_pick(self):
        with self.lock:
            if not self.route_record or not self.last_sample:
                raise ValueError("请先开始教路线，拖到夹取点并保持静止。")
            stamp, captured = self.last_sample
            if stamp<400 or time.monotonic()-captured>.45:
                raise ValueError("采样时间过短或回读中断，扶稳后重试。")
            self.mark_ms=stamp
            self.task=f"夹取点已标记在 {stamp/1000:.2f} 秒，锁定保存时忽略后续回撤。"

    def play_sim(self,plan_id):
        with self.lock:
            plan=self.route_plan
            if not plan or plan["id"]!=plan_id or self.busy or self.hover_mark:
                raise ValueError("请在试悬停前先重新定位预览。")
            self.reviewed_plan(plan["cell"],simulate=True)
            hold_guard.require(p["pulses"] for p in plan["points"])
            self.simulation=(time.monotonic(),plan)

    def simulated_pose(self,now,opened):
        with self.lock:
            if not self.simulation:
                return None
            started,plan=self.simulation
            t=now-started
            if t>8 or self.busy or self.route_plan is not plan or not self.verified or not self.frame or now-self.frame[0]>FRESH_SECONDS:
                self.simulation=None
                return None
            ms=min(1,t/6.5)*plan["duration_ms"]
            import numpy as np
            points=plan["points"]
            ticks=[p["t"] for p in points]
            return [float(np.interp(ms,ticks,q)) for q in zip(*(p["pulses"] for p in points))]+[opened]

    def archive(self,path):
        if path.exists():
            folder=path.parent/"logs"/"before_teach"
            folder.mkdir(parents=True,exist_ok=True)
            shutil.copy2(path,folder/f"{path.stem}-{time.time_ns()}.json")


    def select_color(self, color):
        from block_detection import COLORS
        if color not in COLORS:
            raise ValueError("请选择红、黄、绿或蓝。")
        with self.lock:
            self.color = color
            self.target, self.stable = None, 0
            self.route_plan = None
            self.hover_mark = None

    def key(self, cell):
        if self.board is None:
            raise ValueError("请先登记棋盘。")
        self.board.cell_center(cell)
        return f"{self.board.columns}x{self.board.rows}/{cell}"

    def save(self, key, points):
        record = route_points(points)
        with self.lock:
            cell=key.split("/")[-1]
            ref=self.sparse.points.get(cell)
            if ref and route_template.route_audit(record,ref["xyz"])["retreat"]:
                raise ValueError("录到了回撤段，已保留旧路线。请在两指到位时点「标记夹取点」。")
            self.archive(self.path)
            updated = {**self.saved, key: record}
            temp = self.path.with_suffix(".tmp")
            temp.write_text(json.dumps(updated, ensure_ascii=False), encoding="utf-8")
            temp.replace(self.path)
            self.saved = updated
            self.route_plan = None
            self.hover_mark = None

    def set_task(self, text, busy=False):
        with self.lock:
            self.task, self.busy = text, busy

    def set_anchor_result(self, cell, result, message):
        with self.lock:
            self.anchor_result = {"cell": cell, "result": result, "message": message}

    def clear_hover(self):
        with self.lock:
            self.hover_mark = None
            self.simulation = None
            self.route_plan = None

    def clear_hover_mark(self):
        with self.lock:
            self.hover_mark = None

    def _verified_target(self):
        _, img, _, _ = self.fresh_frame()
        if self.board is None or self.target is None or self.stable < 4:
            raise ValueError("请放入选定颜色的唯一物块，等识别稳定。")
        if not self.verified or not check_board(self.board,img):
            raise ValueError("当前棋盘与登记画面无法核对。请移开遮挡或重新点选四角。")
        return self.target

    def preview_route(self, cell, template=None):
        """Build the translated route for the current target and keep it for hover."""
        with self.lock:
            if self.busy:
                raise ValueError("请先结束当前视觉任务，再重新定位。")
            target = self._verified_target()
            if target["cell"] != cell:
                raise ValueError("识别格子发生变化，请重新定位。")
            board = self.board
            self.clear_hover()
            plan = route_template.choose_plan(
                self.saved, board, self.sparse, cell, target["grid"], template=template or None)
            hold_guard.require(p["pulses"] for p in plan["points"])
            self.plan_seq += 1
            plan.update({
                "id": f"{cell}:{self.plan_seq}", "cell": cell, "grid": list(target["grid"]),
                "epoch": self.board_epoch, "at": time.monotonic(),
                "dimensions": [board.columns, board.rows],
            })
            self.route_plan = plan
            self.hover_mark = None
            return self._plan_summary(plan)

    def _plan_summary(self, plan):
        return {
            "id": plan["id"], "cell": plan["cell"], "template_cell": plan["template_cell"],
            "grid": [round(value, 2) for value in plan["grid"]],
            "pick": plan["pick"], "pitch": plan["pitch"],
            "calibration_pick": plan["calibration_pick"],
            "delta": plan["delta"], "pitch_delta": plan["pitch_delta"],
            "standoff_mm": plan["standoff_mm"],
            "hover_seconds": round(plan["hover_ms"] / 1000.0, 1),
            "duration_seconds": round(plan["duration_ms"] / 1000.0, 1),
            "pick_seconds": round((plan["duration_ms"] - plan["hover_ms"]) / 1000.0
                                  + plan["duration_ms"] / 1000.0 + 1.0, 1),
            "max_error_mm": plan["max_error_mm"], "max_pitch_error": plan["max_pitch_error"],
            "points": len(plan["points"]),
            **{key:plan[key] for key in ("terminal_mm","terminal_deg","vertical_mm","excluded","raw_error_mm","xy_adjust")},
        }

    def _plan_ready(self, cell):
        plan = self.route_plan
        if plan is None:
            raise ValueError("请先点「定位预览」。")
        if time.monotonic() - plan["at"] > PLAN_SECONDS:
            self.route_plan = None
            raise ValueError("定位预览已过期，请重新定位。")
        if plan["epoch"] != self.board_epoch or plan["cell"] != cell:
            self.route_plan = None
            raise ValueError("棋盘或目标变化，请重新定位。")
        return plan

    def reviewed_plan(self, cell, simulate=False):
        """Validate that the plan still matches the live camera target."""
        with self.lock:
            plan = self._plan_ready(cell)
            if not simulate:
                self.require_placement()
            target = self._verified_target()
            if target["cell"] != cell:
                raise ValueError("目标已换格，请重新定位。")
            if max(abs(a - b) for a, b in zip(target["grid"], plan["grid"])) > 0.12:
                raise ValueError("物块位置已变化，请重新定位。")
            return plan

    def mark_route_hover(self, cell, plan_id):
        with self.lock:
            plan = self.route_plan
            if plan is None or plan["id"] != plan_id or plan["cell"] != cell:
                raise ValueError("路线已变化，请重新定位。")
            self.hover_mark = {"cell": cell, "plan_id": plan_id, "when": time.monotonic()}

    def _hover_usable(self):
        mark = self.hover_mark
        plan = self.route_plan
        if mark is None or plan is None or mark["plan_id"] != plan["id"]:
            return False
        if time.monotonic() - mark["when"] > HOVER_SECONDS or time.monotonic() - plan["at"] > PLAN_SECONDS:
            return False
        # Once the arm covers the block the camera may lose it; the pre-grasp
        # readback and the operator's visual check carry the decision instead.
        if not self.verified or self.frame is None or time.monotonic()-self.frame[0]>FRESH_SECONDS:
            return False
        if len(self.frame[3].get(self.color,()))>1:
            return False
        if self.target is not None and self.stable < 4:
            return False
        if self.target is not None and self.stable >= 4:
            return (self.target["cell"] == plan["cell"]
                    and max(abs(a - b) for a, b in zip(self.target["grid"], plan["grid"])) <= 0.12)
        return True

    def reviewed_route_hover(self, cell):
        with self.lock:
            plan = self._plan_ready(cell)
            self.require_placement()
            if not self._hover_usable():
                raise ValueError("请先完成该目标的试悬停。目标或机械臂位置变化后需重新试悬停。")
            return plan

    def release_hover(self):
        with self.lock:
            self.hover_mark = None
            self.simulation = None
            self.route_plan = None

    def hover_ready(self):
        plan = self.route_plan
        if plan is None or not self._hover_usable():
            return None
        return {"cell": plan["cell"], "plan_id": plan["id"],
                "pregrasp": plan["points"][plan["pregrasp"]]["pulses"]}

    def plan_summary(self):
        plan = self.route_plan
        if plan is None or time.monotonic() - plan["at"] > PLAN_SECONDS:
            return None
        return self._plan_summary(plan)

    def snapshot(self):
        with self.lock:
            board = self.board
            fresh = self.frame is not None and time.monotonic() - self.frame[0] <= FRESH_SECONDS
            target = self.target if fresh and self.verified else None
            cells = [key.split("/", 1)[1] for key in self.saved
                     if board and key.startswith(f"{board.columns}x{board.rows}/")]
            return {
                "camera": self.camera, "message": self.message, "frame": self.frame_id if fresh else None,
                "board_status": "棋盘待核对，暂缓动作，请露出四边。" if board and not self.verified else self.board_status,
                "can_reuse":self.can_reuse() and fresh,
                "placement_ok":self.placement_ok and fresh and self.verified,
                "verified":self.verified and fresh, "anchors_here":sorted(self.anchors_here),
                "drift_px":self.drift_px if self.drift_px is not None and math.isfinite(self.drift_px) else None,
                "mark_ms": self.mark_ms, "simulating":self.simulation is not None,
                "frame_age":round(1000*(time.monotonic()-self.frame[0])) if fresh else None,
                "size": list(self.frame[1].shape[:2][::-1]) if fresh else None,
                "boxes": self.frame[3] if fresh else {}, "color": self.color,
                "board": {"vertices": board.vertices, "columns": board.columns, "rows": board.rows,
                          "grid": [[board.project(x, y) for x in range(board.columns + 1)]
                                   for y in range(board.rows + 1)]} if board else None,
                "cells": sorted(cells), "target": target, "stable": self.stable >= 4 and target is not None,
                "task": self.task, "busy": self.busy, "record_route": self.route_record,
                "sparse": self.sparse.status(board), "deepseek": deepseek_advice.available(),
                "anchor_result": self.anchor_result,
                "route": self.plan_summary() if fresh else None,
                "hover_ready": self.hover_ready() if fresh else None,
            }
