from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from threading import Condition
from pathlib import Path
import sys
import time
import math
import textwrap

import cv2
import numpy as np

from .robot import execute, push_row, row_complete, validate_run
from .scene import COLORS, match


class Feed:
    """Only the UI owns the device. Each verification read waits for a newer frame."""
    def __init__(self, timeout):
        self.ready = Condition()
        self.timeout = timeout
        self.closed = False
        self.frame = None
        self.updated = time.monotonic()
        self.step = "Acquiring stable scene"
        self.action = ""

    def publish(self, frame):
        with self.ready:
            self.frame = frame
            self.updated = time.monotonic()
            self.ready.notify_all()

    def close(self):
        with self.ready:
            self.closed = True
            self.ready.notify_all()

    def read(self):
        with self.ready:
            previous = self.updated
            if not self.ready.wait_for(lambda: self.closed or self.updated > previous, self.timeout):
                raise RuntimeError("Timeout waiting for a new camera frame.")
            if self.closed:
                raise RuntimeError("Monitor closed. No further commands.")
            return self.frame

    def check(self):
        if self.closed or time.monotonic() - self.updated > self.timeout:
            raise RuntimeError("Monitor closed or frame expired. No further commands.")

    def report(self, action):
        self.check()
        if action.startswith(("Moving", "Pushing")):
            self.step = action
        self.action = action
        print(action, flush=True)


def perform(feed, vision, planner, print_plan, approved):
    scene = vision.stable_scene(feed)
    if not match(approved, scene, planner.period):
        raise RuntimeError("Scene changed after confirmation. Review the image again.")
    moves = planner.plan(scene)
    if [(m.color, m.to_buffer) for m in moves] != [
            (m.color, m.to_buffer) for m in planner.plan(approved)]:
        raise RuntimeError("Plan changed after confirmation. Review the image again.")
    print_plan(scene, moves)
    execute(vision.cfg, vision, planner, feed, scene, moves)
    feed.report("Row verified.")


def perform_push(feed, vision, planner, approved):
    push_row(vision.cfg, vision, planner, feed, approved)
    feed.report("Push finished. Checking which dominoes are still upright.")
    # A frame grabbed during the return can be published after it. Skip two.
    for _ in range(3):
        frame = feed.read()
    _, counts, view = vision.detect(frame, annotate=True)
    save_evidence(frame, view, "pushed")
    standing = [color for color, n in counts.items() if n]
    feed.report("All dominoes fell." if not standing else
                f"Still upright: {', '.join(standing)}. Check spacing, angle and push settings.")


def push_decision(scene, planner):
    if len(scene) != 3:
        return "Waiting for one upright block per color"
    if not row_complete(planner, scene):
        return "Row not complete. Use 05 first."
    return "Row aligned. Ready to push red"


def decision(scene, planner):
    if len(scene) != 3:
        return "Waiting for one upright block per color"
    try:
        moves = planner.plan(scene)
    except ValueError as exc:
        return str(exc)
    return " > ".join(m.color + (" buffer" if m.to_buffer else " row") for m in moves) or "Row aligned"


def save_evidence(frame, view, event):
    log = getattr(sys.stdout, "log", None)
    if log is None:
        return
    stamp = datetime.now().strftime("%H%M%S-%f")
    for label, image in (("raw", frame), ("overlay", view)):
        if image is None:
            continue
        dest = Path(log.name).with_suffix(f".{event}-{stamp}.{label}.png")
        try:
            ok, data = cv2.imencode(".png", image)
            if not ok:
                raise OSError("PNG encoding failed")
            with dest.open("xb") as out:
                out.write(data.tobytes())
            print(f"{event} image: {dest}", flush=True)
        except (OSError, cv2.error) as exc:
            print(f"Unable to save {dest}: {exc}")


def monitor(vision, planner, camera, print_plan, *, run=False, push=False, collector=None,
            synthetic=False, ui=None):
    run = run or push
    title = "Domino Row"
    cfg = vision.cfg
    cal = vision.calibration
    latest = display = None
    feed = Feed(cfg["camera"]["timeout_s"])
    marks = {**planner.targets, "buffer": planner.buffer}
    points = cal.pixels([p.xy for p in marks.values()])
    outlines = {name: np.rint(cal.pixels(cv2.boxPoints(planner.tool_footprint(p)))).astype(np.int32)
                for name, p in marks.items()}
    try:
        validate_run(cfg, cal)
        gate = "XY checked / verify physical alignment"
    except ValueError as exc:
        gate = "Offline / no motion" if synthetic else "RUN LOCKED / see console"
        print(f"Run locked: {exc}", flush=True)

    def click(event, x, y, flags, userdata):
        if (event != cv2.EVENT_LBUTTONDOWN or latest is None
                or not (0 <= x < latest.shape[1] and 0 <= y < latest.shape[0])):
            return
        sample = latest[y:y+1, x:x+1]
        code = cv2.COLOR_RGB2YCrCb if cfg["vision"]["legacy_rgb_to_ycrcb"] else cv2.COLOR_BGR2YCrCb
        print(f"image_px={[x,y]} BGR={sample[0,0].tolist()} YCrCb={cv2.cvtColor(sample, code)[0,0].tolist()} "
              f"HSV={cv2.cvtColor(sample, cv2.COLOR_BGR2HSV)[0,0].tolist()} "
              f"estimated_base_xy_mm={(cal.xy([(x,y)])[0]*1000).round(2)}", flush=True)
        if collector:
            collector.pixel = [x, y]
            collector.note = f"Selected {x},{y}. Align, stop, press T."

    if ui is None:
        cv2.namedWindow(title, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(title, 1152, 720)
        cv2.setMouseCallback(title, click)
    previous = None
    worker = ThreadPoolExecutor(max_workers=1)
    task = None
    try:
        while True:
            latest = camera.read()
            scene, counts, view = vision.detect(latest, annotate=True)
            if run and task is not None and task.done():
                return task.result()
            cv2.polylines(view, [np.int32(cal.pixel_hull)], True, (80, 210, 120), 2)
            if not collector and task is None:
                for block in scene.values():
                    footprint = planner.tool_footprint(block)
                    if not planner.tool_fits(footprint):
                        box = np.rint(cal.pixels(cv2.boxPoints(footprint))).astype(np.int32)
                        cv2.polylines(view, [box], True, (0, 100, 255), 2, cv2.LINE_AA)
            for name, mark in zip(marks, points):
                x, y = map(round, mark)
                if 0 <= x < view.shape[1] and 0 <= y < view.shape[0]:
                    cv2.polylines(view, [outlines[name]], True, (80,80,80), 1, cv2.LINE_AA)
                    for ink, width in [((25,25,25),4), ((255,255,255),1)]:
                        cv2.drawMarker(view, (x,y), ink, cv2.MARKER_TILTED_CROSS, 18, width)
                        cv2.putText(view, "to "+name, (x+12,y+24), 0, .55, ink, width, cv2.LINE_AA)
            if collector:
                for i, (px, _) in enumerate(collector.pairs, 1):
                    cv2.putText(view, str(i), tuple(px), 0, .8, (80,255,100), 2)
                if collector.pixel:
                    cv2.drawMarker(view, tuple(collector.pixel), (255,255,0))
            mode = "PUSH" if push else "RUN" if run else "CALIBRATE" if collector else "PREVIEW / no motion"
            if synthetic:
                mode = "DEMO / synthetic image"
            lines = [mode, gate, cal.mode, "", "BASE XY mm / angle deg"]
            for color in COLORS:
                p = scene.get(color)
                lines.append(f"{color:7} {p.x*1000:6.1f} {p.y*1000:6.1f} {math.degrees(p.angle):5.1f}"
                             if p else f"{color}: {counts[color]} candidates")
            lines.append("")
            if push and task is None:
                lines += ["CHECK CLEARANCE / PUSH PATH", push_decision(scene, planner),
                          "ENTER to push red", "Q cancels without motion"]
            elif run and task is None:
                lines += ["CHECK CLEARANCE / TCP / IMAGE", decision(scene, planner),
                          "ENTER to plan and execute", "Q cancels without motion"]
            elif run:
                lines += ["COMMAND", feed.step, feed.action, "Live detections for display only"]
            elif collector:
                lines += [f"{len(collector.pairs)} pairs / need {max(5, collector.retained+2)}+", collector.note,
                          "Last point = independent test", "T sample / U undo / S save"]
            else:
                hint = decision(scene, planner)
                lines += ["TRIAL PLAN / current frame", hint, "", "Click image for pixel and color",
                          "P: save raw + overlay", "Gray outline = rejected"]
                if previous != hint:
                    print(f"Preview: {hint}", flush=True)
                    previous = hint
            lines += ["", "Q / Esc: close", "Active move may finish" if run else ""]
            panel = np.full((view.shape[0], 430, 3), (35,27,23), np.uint8)
            y = 42
            for i, line in enumerate(lines):
                for part in textwrap.wrap(line, width=32) or [""]:
                    ink = (80,190,255) if i == 1 else (180,238,135) if i in (0,4,9) else (245,245,245)
                    cv2.putText(panel, part, (16,y), 0, .62, ink, 1, cv2.LINE_AA)
                    y += 38
            display = np.hstack([view, panel])
            if ui is None:
                cv2.imshow(title, display)
                key = cv2.waitKey(10) & 255
                if cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1:
                    key = 27
            else:
                key, point = ui.present(display, collector, task is not None, scene)
                if point is not None and task is None:
                    click(cv2.EVENT_LBUTTONDOWN, *point, None, None)
            if key in (27, ord("q")):
                if run:
                    feed.close()
                    raise RuntimeError("Run cancelled. Current command may finish. Check UR3 and gripper.")
                return
            if key == ord("p") and task is None:
                save_evidence(latest, display, "sample")
            if run and task is None and key in (10, 13) and len(scene) == 3:
                save_evidence(latest, display, "approved")
            if run:
                feed.publish(latest)
            if push and task is None and key in (10, 13):
                if len(scene) == 3 and row_complete(planner, scene):
                    task = worker.submit(perform_push, feed, vision, planner, scene)
                else:
                    print(f"Cannot push: {push_decision(scene, planner)} {counts}", flush=True)
            elif run and task is None and key in (10, 13):
                if len(scene) == 3:
                    planner.plan(scene)
                    task = worker.submit(perform, feed, vision, planner, print_plan, scene)
                else:
                    print(f"Cannot start: need one upright block per color. {counts}", flush=True)
            if collector:
                try:
                    if collector.handle(key):
                        return
                except Exception as exc:
                    collector.note = "Error - see console. U to undo."
                    print(f"Calibration error: {exc}", flush=True)
    except Exception:
        feed.close()
        if run:
            save_evidence(latest, display, "failure")
        raise
    finally:
        feed.close()
        if ui is None:
            cv2.destroyAllWindows()
        worker.shutdown(wait=True)
