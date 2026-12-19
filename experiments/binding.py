"""单次运行的观察器。串口线程只入队，结束后由会话所有者收尾。"""
from queue import SimpleQueue
import re
from threading import Thread
from time import monotonic_ns

from .recorder import Recorder
from .validate_run import validate

POSITION = re.compile(rb"#00([0-5])P([0-9]{4})T([0-9]{4})!")
QUERY = re.compile(rb"(?:#00[0-5]PRAD|\$BUS:00[0-5])!")


class RunTap:
    def __init__(self, recorder, clock=None):
        self.run = recorder
        self.clock = clock or (lambda: (monotonic_ns()-recorder.start)//1_000_000)
        self.queue = SimpleQueue()
        self.worker = Thread(target=self._drain, daemon=True)
        self.worker.start()
        self.failure = self.error = self.vision = self.result = None
        self.checks = [[] for _ in range(6)]
        self.stopped = False

    def __enter__(self):
        return self

    def __exit__(self, exc, value, tb):
        if not self.run.closed:
            reason = f"{exc.__name__} {value}" if exc else "未显式结束"
            self._close("aborted", None, None, "会话中断 · "+reason, {})

    def _drain(self):
        while (item := self.queue.get()) is not None:
            try:
                self.run.event(**item)
            except Exception as exc:
                self.error = str(exc)

    def _event(self, kind, axis, p, **extra):
        try:
            self.queue.put(dict(kind=kind, axis=axis, p=p, t_ms=self.clock(), **extra))
        except Exception as exc:
            self.error = str(exc)

    def sent(self, frame, written=None):
        if isinstance(written, int) and written != len(frame):
            self.fail("写帧", "短写")
            return
        if QUERY.fullmatch(frame):
            return
        if frame == b"$DST!":
            self.stopped = True
            self.fail("停止", "已发 DST")
        match = POSITION.fullmatch(frame)
        if match:
            axis, pulse, duration = map(int, match.groups())
            self._event("target", axis, pulse, duration_ms=duration)
        else:
            self._event("packet", None, None, frame=frame.decode("ascii", "backslashreplace"))

    def read(self, axis, p, *, endpoint=False, reason=None, **extra):
        if p is None:
            extra["reason"] = reason or "超时或回包无效"
        if endpoint:
            self.checks[axis].append(p)
            extra["endpoint"] = True
        self._event("read", axis, p, **extra)

    def fail(self, stage, message):
        if not self.failure or self.failure == "停止 · 已发 DST":
            self.failure = f"{stage} · {message}"

    def compare(self, ref, sample, board, sparse, confirmed):
        from endpoint_check import compare
        result = compare(ref, sample, board, sparse, confirmed)
        self.vision = dict(confirmed=confirmed, preview_available=result["preview"] is not None,
                           vision_xy_mm=result["vision_xy"], relative_fk_xy_mm=result["relative_fk"][:2],
                           reason=result["reason"], px=result["px"])
        return result

    def finish(self, *, estop, safety_ok, ok=None, reason="", vision=None, defer_vision=False, **summary):
        if vision is not None:
            self.vision = vision
        success = (ok is True or self.result is True) and ok is not False
        if self.failure or self.stopped or safety_ok is not True or estop is not False:
            success = False
        self._close("ok" if success else "failed", estop, safety_ok,
                    " / ".join(filter(None, (self.failure, reason))) or
                    ("" if success else "结束 · 未获成功或安全确认"), summary, defer_vision)
        return validate(self.run.path)

    def _close(self, status, estop, safety_ok, reason, summary, defer_vision=False):
        self.queue.put(None)
        self.worker.join()
        if self.error:
            status, reason = "aborted", "记录异常 · "+self.error
        self.run.finish(dict(summary, status=status, estop=estop, safety_ok=safety_ok,
                             reason=reason, endpoint_reads=self.checks), self.vision,
                        defer_vision=defer_vision)

    def bind(self, session):
        """在 start/connect 前绑定一个 ExecuteSession 或 JogLink，保留原回调。"""
        from live_execute import ExecuteSession, JogLink
        if not isinstance(session, (ExecuteSession, JogLink)):
            raise TypeError("仅支持执行或点动会话")
        session.link = ObservedLink(session.link, self)
        session.reader = ObservedReader(session.reader, self)

        def observe(name, handler):
            previous = getattr(session, name)

            def callback(*args):
                handler(*args)
                if previous:
                    previous(*args)
            setattr(session, name, callback)

        def result(message, ok):
            self.result = ok
            if not ok:
                self.fail("执行或点动", message)

        if isinstance(session, ExecuteSession):
            session.pick._feedback = ObservedReader(session.pick._feedback, self)
            observe("on_finish", result)
        else:
            observe("on_result", lambda ok, *args: result(args[-1], ok))
            observe("on_lost", lambda message: self.fail("失联", message))
        return session


class ObservedLink:
    def __init__(self, link, tap):
        self.link, self.tap = link, tap

    def __getattr__(self, key):
        return getattr(self.link, key)

    def write(self, frame):
        n = self.link.write(frame)
        self.tap.sent(frame, n)
        return n


class ObservedReader:
    """逐个记录 PositionReader 已解析的值，不能将整轮完成时刻当成首读。"""
    def __init__(self, reader, tap):
        self.reader, self.tap = reader, tap

    def __getattr__(self, key):
        return getattr(self.reader, key)

    def on_event(self, event, now):
        r = self.reader
        axis = r._axis
        pending = axis is not None and axis not in r._scan
        r.on_event(event, now)
        if pending and axis in r._scan:
            self.tap.read(axis, r._scan[axis], reason="回包无效")

    def tick(self, write, now):
        r = self.reader
        if r.active and r._axis not in r._scan and now >= r._deadline:
            self.tap.read(r._axis, None, reason="回读超时")
        return r.tick(write, now)


def record_run(*args, clock=None, **kwargs):
    return RunTap(Recorder.start_run(*args, **kwargs), clock)
