if __name__ == "__main__":
    from .startup import launch
    raise SystemExit(launch())

import argparse
import math
from pathlib import Path
import traceback
import sys

import cv2
import numpy as np

from .camera import OpenCVCamera, open_camera
from .planner import Planner, rect
from .live import monitor
from .alignment import Collector
from .robot import push_settings, receive_connection, validate_run
from .scene import Block, COLORS, Vision, load_settings, match


EXAMPLE = Path(__file__).resolve().parents[1] / "config.example.json"


def trial_plan(scene, planner):
    try:
        moves = planner.plan(scene)
    except ValueError as exc:
        print("04 blocked. " + "\n".join(planner.trial_diagnosis(scene) or [str(exc)]))
        return 1
    print_plan(scene, moves)
    return 0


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


def audit(vision, args):
    """Separate segmentation displacement from mapping error on a frozen frame."""
    pixel = np.array(args.pixel, dtype=float)
    actual = np.array(args.xy_mm, dtype=float)
    h, w = vision.shape[:2]
    if (not np.isfinite([pixel, actual]).all() or (pixel < 0).any()
            or (pixel >= [w, h]).any()):
        raise ValueError("Expected an in-frame pixel and finite Base XY in mm.")
    cal = vision.calibration
    spec = vision.cfg["calibration"]
    if cv2.pointPolygonTest(cal.pixel_hull, tuple(pixel), False) < 0:
        raise ValueError("Check pixel outside calibration hull.")
    print("OFFLINE ONLY. Manual pixel", pixel, "measured Base XY mm", actual)
    for name, xy in [
        ("active " + cal.mode, cal.xy([pixel])[0] * 1000),
        ("VLM fixed depth", cal._reference_xy(dict(spec, top_z_m=None), pixel[None])[0] * 1000),
    ]:
        print(f"{name}: XY mm {xy.round(3)}, measured minus predicted {(actual-xy).round(3)}, "
              f"error {np.linalg.norm(actual-xy):.3f} mm")
    if args.image:
        frame = load_image(args.image)
        if frame.shape != vision.shape:
            raise ValueError(f"Need original {w}x{h} image without crop or resize.")
        rejected = {}
        faces = vision.top_faces(frame, True, rejected)[args.color]
        print(f"{args.color}: {len(faces)} candidates")
        for contour in rejected[args.color]:
            center, size, _ = cv2.minAreaRect(contour)
            sides = cv2.minAreaRect(cal.xy(contour).astype(np.float32))[1]
            print(f"Rejected silhouette at {np.round(center,1)} px, size {np.round(size,1)} px, "
                  f"apparent size {(np.array(sides)*1000).round(1)} mm on active plane. "
                  "Check hull, shape, dimensions and top/side contrast.")
        for face in faces:
            delta = face.pose.xy * 1000 - cal.xy([pixel])[0] * 1000
            method = "rim" if face.rim else "split" if face.split else "solid"
            print(f"{method} auto px {np.round(face.pixel_center, 2)}, auto minus manual px "
                  f"{np.round(face.pixel_center-pixel, 2)}, center shift {np.linalg.norm(delta):.3f} mm, "
                  f"total error {np.linalg.norm(face.pose.xy * 1000 - actual):.3f} mm")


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


def demo(cfg, show=False, ui=None):
    vision = Vision(cfg)
    planner = Planner(cfg, vision.calibration)
    shuffled = {
        "red": planner.targets["yellow"],
        "yellow": planner.targets["red"],
        "blue": Block(0.38, -0.11, math.radians(35)),
    }
    if show:
        class Synthetic:
            def read(self):
                return demo_frame(vision, shuffled)
        monitor(vision, planner, Synthetic(), print_plan, synthetic=True, ui=ui)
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


def main(argv=None, *, default_config=None, ui=None):
    parser = argparse.ArgumentParser(description="UR3 domino placement")
    parser.add_argument("--config", type=Path)
    modes = parser.add_subparsers(dest="mode", required=True)
    offline = modes.add_parser("demo", help="Offline vision and planner test.")
    offline.add_argument("--view", action="store_true", help="Open the monitor on a synthetic frame.")
    modes.add_parser("cameras", help="Test OpenCV indices 0 through 4 without changing settings.")
    modes.add_parser("preview", help="Inspect the live camera and sample pixels.")
    calibration = modes.add_parser("calibrate", help="Click marks and sample stationary TCP with T.")
    calibration.add_argument("--output", type=Path, default=Path("calibrated.json"))
    calibration.add_argument("--extend", action="store_true", help="Keep measured pairs and add new outer points.")
    photo_mode = modes.add_parser("inspect", help="Check posture in a reference photo using pixel coordinates only.")
    photo_mode.add_argument("--image", type=Path, required=True)
    check = modes.add_parser("audit", help="Offline pixel / measured Base XY comparison. No motion.")
    check.add_argument("--pixel", type=float, nargs=2, required=True)
    check.add_argument("--xy-mm", type=float, nargs=2, required=True)
    check.add_argument("--image", type=Path)
    check.add_argument("--color", choices=COLORS, default="blue")
    snapshot_mode = modes.add_parser("capture", help="Save one native camera frame as a PNG.")
    snapshot_mode.add_argument("--output", type=Path, required=True)
    plan_mode = modes.add_parser("plan", help="Print a plan without touching the robot.")
    plan_mode.add_argument("--image", type=Path)
    modes.add_parser("tcp", help="Read the current UR3 TCP pose.")
    modes.add_parser("run", help="Execute and verify the row with the UR3.")
    modes.add_parser("push", help="Push the finished row from red toward yellow, then return.")
    args = parser.parse_args(argv if argv is not None else sys.argv[1:] or ["preview"])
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
        print(f"Mode: {args.mode} | Config: {path.resolve()}", flush=True)
        cfg = load_settings(path)
        if args.mode == "demo":
            demo(cfg, args.view, ui=ui)
            return 0
        if args.mode == "cameras":
            found = []
            for index in range(5):
                try:
                    device = OpenCVCamera({**cfg["camera"], "index": index})
                except (RuntimeError, cv2.error) as exc:
                    print(exc)
                    continue
                device.close()
                found.append(index)
            print(f"Indices with requested resolution: {found}. Verify identity in preview.")
            return 0 if found else 1
        if args.mode == "tcp":
            with receive_connection(cfg["robot"]["ip"]) as read:
                pose = read.getActualTCPPose()
                if len(pose) != 6:
                    raise RuntimeError("No TCP pose received.")
                print([round(x, 6) for x in pose])
            return 0
        vision = Vision(cfg)
        if args.mode == "audit":
            audit(vision, args)
            return 0
        if args.mode == "inspect":
            inspect_photo(vision, load_image(args.image))
            return 0
        print(f"Calibration: {vision.calibration.mode}")
        planner = Planner(cfg, vision.calibration)
        if args.mode == "plan" and args.image is not None:
            image = load_image(args.image)
            scene = read_scene(vision, image)
            return trial_plan(scene, planner)
        if args.mode in ("run", "push"):
            validate_run(cfg, vision.calibration)
        if args.mode == "push":
            push = push_settings(cfg)
            print(f"Push: Z {push['z_m']*1000:.2f} mm, from {push['start_back_m']*1000:.0f} mm behind "
                  f"to {push['end_past_center_m']*1000:.0f} mm past red center, "
                  f"{push['speed_m_s']:.2f} m/s, {push['acceleration_m_s2']:.1f} m/s², gripper open", flush=True)
        with open_camera(cfg["camera"]) as camera:
            if args.mode in ("preview", "calibrate", "run", "push"):
                collector = Collector(cfg, args.output, args.extend) if args.mode == "calibrate" else None
                monitor(vision, planner, camera, print_plan, run=args.mode == "run",
                        push=args.mode == "push", collector=collector, ui=ui)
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
            return trial_plan(scene, planner)
        return 0
    except KeyboardInterrupt:
        print("Interrupted.", file=sys.stderr)
        return 130
    except Exception as exc:
        traceback.print_exc()
        print(f"Error [{args.mode}] {path.resolve()} | {type(exc).__name__}: {exc}", file=sys.stderr)
        return 1
