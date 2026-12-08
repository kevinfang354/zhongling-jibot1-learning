"""Open the real window against the protocol emulator, run one plan, cancel another.

A manual check of the window layer: it opens a window for a few seconds and never
touches the arm.   python tests/gui_smoke.py
"""

import sys
import time
from dataclasses import replace
from pathlib import Path
from tkinter import messagebox

TOOL_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOL_DIR))

import tkinter as tk  # noqa: E402

import jibot_lab  # noqa: E402,F401  (puts LAB on sys.path)
import live_execute  # noqa: E402
from arm_link import FakeArm  # noqa: E402
from console import enable_utf8_console  # noqa: E402
from pick_sequence import load_profile  # noqa: E402

HOME = dict(enumerate((1500, 2200, 2200, 850, 1500, 1500)))


def pump(root, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        root.update()
        time.sleep(0.02)


def wait_for(root, predicate, seconds=60):
    deadline = time.monotonic() + seconds
    while not predicate() and time.monotonic() < deadline:
        root.update()
        time.sleep(0.03)


def main():
    profile = replace(load_profile(), move_time=400, jaw_time=200, jaw_open_offset=0)
    root = tk.Tk()
    app = live_execute.ExecutingApp(
        root, link=FakeArm(HOME, lag_s=0.01), arm_link=lambda: FakeArm(HOME, lag_s=0.01),
        profile_loader=lambda: profile)
    app.port.set("emulator")
    app.move_fields["duration"].set("400")  # keep the check short; the tab defaults to 4000
    app.connect()
    wait_for(root, lambda: app.mirror.ready, 5)
    print("connected:", app.mirror.ready)

    app.preview_execute()
    print("preview:", app.execute_message.get().replace("\n", " | "))

    messagebox.askokcancel = lambda *args, **kwargs: True
    app.start_execute()
    print("started:", app.session is not None, "| controls locked:", app.replay is app.execute_hold)
    wait_for(root, lambda: app.session is None)
    pump(root, 1.5)
    print("final:", app.execute_message.get())
    print("mirror ready again:", app.mirror.ready)

    app.start_execute()
    wait_for(root, lambda: app.session is not None and app.session.phase == "run", 10)
    app.stop()
    print("stop requested:", app.session.stop_deadline is not None)
    wait_for(root, lambda: app.session is None)
    pump(root, 1.5)
    print("after stop:", app.execute_message.get())
    print("mirror ready again:", app.mirror.ready)

    app.execute_mode.set("pick")
    app.preview_execute()
    print("pick preview:", app.execute_message.get().replace("\n", " | "))

    # Jog the selected joint by +1 degree with no calibration.
    app.quick_axis.set(1)
    app.toggle_jog()
    wait_for(root, lambda: app.jog_link is not None and app.jog_link.ready, 5)
    print("jog ready:", app.jog_link is not None and app.jog_link.ready, "|", app.jog_status.get())
    app.jog(1)
    wait_for(root, lambda: app.jog_link is not None and app.jog_link.ready and "偏差" in app.jog_status.get(), 10)
    print("after +1°:", app.jog_status.get(), "| simulation angle:", app.axis_values[1].get())
    app.toggle_jog()
    pump(root, 1.5)
    print("mirror ready again:", app.mirror.ready)

    app.close()
    print("closed:", not app.running)


if __name__ == "__main__":
    enable_utf8_console()
    main()
