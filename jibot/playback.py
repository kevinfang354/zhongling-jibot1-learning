"""只规划，不探测版本、开串口或选择试验档。"""
import board_flow
import native_replay
import smooth_motion
import teach_motion


def plan(recording, profile, *, speed=1.0, calibration=None, tier=None):
    """返回路点、长段事件和描述信息。双向标定仅适用于电脑组帧。"""
    events = []
    info = None
    if profile == "stream":
        if calibration or speed != 1.0:
            raise ValueError("仅电脑组帧支持倍率与标定")
        points, events, info = smooth_motion.plan(recording, tier=tier, params_path=smooth_motion.PARAMS_FILE)
    elif profile in ("dense", "group"):
        planner = teach_motion.plan if profile == "dense" else teach_motion.continuous_plan
        points = planner(recording, speed, calibration=calibration)
    elif calibration or speed != 1.0:
        raise ValueError("仅电脑组帧支持倍率与标定")
    elif profile == "native":
        points, events = native_replay.plan(recording)
    elif profile in ("board_ip1", "board_ip2"):
        planner = board_flow.prepare if profile == "board_ip1" else board_flow.prepare_smooth
        points = planner(recording)
        board_flow.check_cubic(points)
    else:
        raise ValueError("未知复现方式")
    return points, events, info or dict(profile=profile, duration_ms=points[-1][0])
