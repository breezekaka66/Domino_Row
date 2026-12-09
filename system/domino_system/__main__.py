import argparse
import math
from pathlib import Path
import subprocess
import sys

import cv2
import numpy as np

from .camera import open_camera
from .planner import Planner, rect
from .robot import execute, receive_connection, validate_run
from .scene import Block, COLORS, Vision, load_settings, match


EXAMPLE = Path(__file__).resolve().parents[1] / "config.example.json"


def print_plan(scene, moves):
    for color in COLORS:
        p = scene[color]
        print(f"{color}: ({p.x:.4f}, {p.y:.4f}) m, top edge {math.degrees(p.angle):.1f} degrees")
    if not moves:
        print("All dominoes are already in place.")
    for index, move in enumerate(moves, 1):
        slot = "buffer" if move.to_buffer else "row"
        dest = move.target
        print(f"{index}. {move.color} to {slot}: ({dest.x:.4f}, {dest.y:.4f}) m")


def read_scene(vision, image):
    scene, counts, _ = vision.detect(image)
    if len(scene) != len(COLORS):
        raise RuntimeError(f"Expected one upright domino per color. Accepted contours: {counts}.")
    return scene


def load_image(path):
    image = cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError(f"Cannot read image: {path}")
    return image


def inspect_photo(vision, image):
    scale = min(1.0, 960 / max(image.shape[:2]))
    small = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA) if scale < 1 else image
    for color, faces in vision.top_faces(small, calibrated=False).items():
        centers = [tuple(round(coordinate / scale) for coordinate in face.pixel_center) for face in faces]
        print(f"{color}: {len(faces)} upright candidates, pixel centers {centers}")


def preview(vision, planner, camera):
    title = "Domino Row camera"
    cv2.namedWindow(title, cv2.WINDOW_NORMAL)
    latest = [None]

    def inspect_pixel(event, x, y, flags, userdata):
        frame = latest[0]
        if (event == cv2.EVENT_LBUTTONDOWN and frame is not None
                and 0 <= y < frame.shape[0] and 0 <= x < frame.shape[1]):
            bgr = frame[y, x]
            transform = (cv2.COLOR_RGB2YCrCb if vision.cfg["vision"]["legacy_rgb_to_ycrcb"]
                         else cv2.COLOR_BGR2YCrCb)
            values = cv2.cvtColor(bgr.reshape(1, 1, 3), transform)[0, 0]
            hsv = cv2.cvtColor(bgr.reshape(1, 1, 3), cv2.COLOR_BGR2HSV)[0, 0]
            print(f"image_px=[{x}, {y}] BGR={bgr.tolist()} YCrCb={values.tolist()} HSV={hsv.tolist()}", flush=True)

    cv2.setMouseCallback(title, inspect_pixel)
    places = [*planner.targets.values(), planner.buffer]
    labels = [*planner.targets, "buffer"]
    marks = np.rint(vision.calibration.pixels([p.xy for p in places])).astype(int)
    try:
        while True:
            frame = camera.read()
            latest[0] = frame
            _, count, overlay = vision.detect(frame, annotate=True)
            for mark, label in zip(marks, labels):
                point = tuple(map(int, mark))
                cv2.drawMarker(overlay, point, (255, 255, 255), cv2.MARKER_CROSS, 18, 2)
                cv2.putText(overlay, label, (point[0] + 8, point[1] + 18),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)
            cv2.putText(overlay, f"Contours {count} / {vision.calibration.mode}", (18, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)
            cv2.imshow(title, overlay)
            if cv2.waitKey(10) & 0xFF in {ord("q"), 27} or cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1:
                return
    finally:
        cv2.destroyAllWindows()


def demo_frame(vision, scene):
    image = np.full(vision.shape, 210, np.uint8)
    dims = vision.cfg["domino"]
    for color, p in scene.items():
        limits = vision.cfg["vision"]["thresholds_ycrcb"][color]
        mid = np.asarray(np.mean(limits, axis=0), dtype=np.uint8).reshape(1, 1, 3)
        mode = (cv2.COLOR_YCrCb2RGB if vision.cfg["vision"]["legacy_rgb_to_ycrcb"]
                else cv2.COLOR_YCrCb2BGR)
        ink = tuple(map(int, cv2.cvtColor(mid, mode)[0, 0]))
        outline = cv2.boxPoints(rect(p, dims["width_m"], dims["thickness_m"]))
        pixels = np.rint(vision.calibration.pixels(outline)).astype(np.int32)
        cv2.fillConvexPoly(image, pixels, ink)
        cap = cv2.boxPoints(rect(p, dims["width_m"] * 0.87, dims["thickness_m"] * 0.87))
        cap_pixels = np.rint(vision.calibration.pixels(cap)).astype(np.int32)
        cv2.fillConvexPoly(image, cap_pixels, (125, 177, 218))
    return image


def demo(cfg):
    vision = Vision(cfg)
    planner = Planner(cfg, vision.calibration)
    shuffled = {
        "red": planner.targets["yellow"],
        "yellow": planner.targets["red"],
        "blue": Block(0.38, -0.11, math.radians(35)),
    }
    scene = read_scene(vision, demo_frame(vision, shuffled))
    if not match(shuffled, scene, planner.period):
        raise RuntimeError("Demo failed to recover the rendered domino poses.")
    moves = planner.plan(scene)
    print_plan(scene, moves)
    for move in moves:
        if not planner.can_move(scene, move.color, move.target):
            raise RuntimeError("Demo found an obstructed step in its plan.")
        scene = read_scene(vision, demo_frame(vision, {**scene, move.color: move.target}))
    if not any(move.to_buffer for move in moves) or not match(scene, planner.targets, planner.period):
        raise RuntimeError("Demo failed to verify the row or exercise the buffer.")
    print("Simulated row verified from image through planning and final placement.")


def main(argv=None, *, default_config=None):
    parser = argparse.ArgumentParser(description="UR3 domino placement")
    parser.add_argument("--config", type=Path)
    modes = parser.add_subparsers(dest="mode", required=True)
    modes.add_parser("demo", help="Offline vision and planner test.")
    modes.add_parser("preview", help="Inspect the live camera and sample pixels.")
    photo_mode = modes.add_parser("inspect", help="Check posture in a reference photo using pixel coordinates only.")
    photo_mode.add_argument("--image", type=Path, required=True)
    snapshot_mode = modes.add_parser("capture", help="Save one native camera frame as a PNG.")
    snapshot_mode.add_argument("--output", type=Path, required=True)
    plan_mode = modes.add_parser("plan", help="Print a plan without touching the robot.")
    plan_mode.add_argument("--image", type=Path)
    modes.add_parser("tcp", help="Read the current UR3 TCP pose.")
    modes.add_parser("run", help="Execute and verify the row with the UR3.")
    args = parser.parse_args(argv)
    path = args.config
    if path is None:
        if args.mode == "demo":
            path = EXAMPLE
        elif default_config is not None:
            path = default_config
        else:
            local = EXAMPLE.with_name("config.local.json")
            path = local if local.is_file() else EXAMPLE

    try:
        cfg = load_settings(path)
        if args.mode == "demo":
            demo(cfg)
            return 0
        if args.mode == "tcp":
            with receive_connection(cfg["robot"]["ip"]) as read:
                pose = read.getActualTCPPose()
                if len(pose) != 6:
                    raise RuntimeError("No TCP pose received.")
                print([round(x, 6) for x in pose])
            return 0
        vision = Vision(cfg)
        if args.mode == "inspect":
            inspect_photo(vision, load_image(args.image))
            return 0
        print(f"Calibration: {vision.calibration.mode}")
        planner = Planner(cfg, vision.calibration)
        if args.mode == "plan" and args.image is not None:
            image = load_image(args.image)
            scene = read_scene(vision, image)
            print_plan(scene, planner.plan(scene))
            return 0
        if args.mode == "run":
            validate_run(cfg, vision.calibration)
        with open_camera(cfg["camera"]) as camera:
            if args.mode == "preview":
                preview(vision, planner, camera)
                return 0
            if args.mode == "capture":
                frame = camera.read()
                if frame.shape != vision.shape:
                    raise RuntimeError(f"Unexpected camera resolution: {frame.shape}.")
                ok, encoded = cv2.imencode(".png", frame)
                if not ok:
                    raise RuntimeError("Could not encode camera frame.")
                with args.output.open("xb") as file:
                    file.write(encoded.tobytes())
                print(f"Saved {args.output} at {frame.shape[1]}×{frame.shape[0]}.")
                return 0
            scene = vision.stable_scene(camera)
            moves = planner.plan(scene)
            print_plan(scene, moves)
            if args.mode == "run":
                execute(cfg, vision, planner, camera, scene, moves)
                print("Row verified.")
        return 0
    except KeyboardInterrupt:
        print("Interrupted.", file=sys.stderr)
        return 130
    except (OSError, ValueError, TypeError, KeyError, RuntimeError, ImportError, subprocess.SubprocessError,
            cv2.error, np.linalg.LinAlgError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
