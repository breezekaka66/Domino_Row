"""Collect a plane fit with an independent check, without opening RTDE Control."""
from copy import deepcopy
import json
import time

import cv2
import numpy as np

from .planner import Planner
from .robot import receive_connection
from .scene import Calibration, POSITION_TOLERANCE


def verify(cfg, calibration):
    spec = cfg["calibration"]
    if spec.get("camera_settings") != cfg["camera"]:
        raise ValueError("Calibration missing or camera settings changed. Use calibrate again.")
    if "check_px" not in spec or "check_xy_m" not in spec:
        raise ValueError("Missing independent calibration.check_px and check_xy_m. Use calibrate.")
    px = np.asarray(spec["check_px"], dtype=float)
    xy = np.asarray(spec["check_xy_m"], dtype=float)
    if (px.shape != (2,) or xy.shape != (2,) or not np.isfinite([px, xy]).all()
            or cv2.pointPolygonTest(calibration.pixel_hull, tuple(px), False) < 0
            or np.min(np.linalg.norm(spec["image_px"] - px, axis=1)) < 10):
        raise ValueError("Use a separate check point inside the fitted area, away from fit points.")
    error = np.linalg.norm(calibration.xy([px])[0] - xy)
    print(f"Fit residuals mm {calibration.errors_mm.round(3)}, independent check {1000*error:.3f} mm")
    if not error <= POSITION_TOLERANCE:
        raise ValueError(f"Independent XY error {1000*error:.3f} mm exceeds 2 mm. Repeat calibration.")
    planner = Planner(cfg, calibration)
    for name, pose in {**planner.targets, "buffer": planner.buffer}.items():
        if not planner.tool_fits(planner.tool_footprint(pose)):
            raise ValueError(f"{name} gripper footprint outside XY limits or calibration hull.")


def fit(cfg, pairs):
    if len(pairs) < 5:
        raise ValueError("Need at least four corners plus a final independent check point.")
    result = deepcopy(cfg)
    px, xy = zip(*pairs)
    result["calibration"].update(camera_settings=deepcopy(cfg["camera"]), image_px=list(px[:-1]), robot_xy_m=list(xy[:-1]),
                                 check_px=px[-1], check_xy_m=xy[-1], require_paired_points=True)
    verify(result, Calibration(result))
    return result


def stationary_xy(ip):
    with receive_connection(ip) as rx:
        poses = []
        for _ in range(5):
            pose = np.asarray(rx.getActualTCPPose())
            speed = np.asarray(rx.getActualTCPSpeed())
            if (not rx.isConnected() or pose.shape != (6,) or speed.shape != (6,)
                    or not np.isfinite([pose, speed]).all() or np.linalg.norm(speed) > 0.001):
                raise RuntimeError("No stationary TCP. Wait until stopped and press T again.")
            poses.append(pose[:2])
            time.sleep(0.08)
        if np.max(np.ptp(poses, axis=0)) > 0.0002:
            raise RuntimeError("TCP drift during sampling. Retry.")
        return np.mean(poses, axis=0).tolist()


class Collector:
    def __init__(self, cfg, output, extend=False):
        self.cfg, self.output = cfg, output
        self.pixel = None
        self.pairs = []
        if extend:
            base = Calibration(cfg)
            verify(cfg, base)
            spec = cfg["calibration"]
            self.pairs = list(zip(spec["image_px"], spec["robot_xy_m"]))
            self.original = base
        self.retained = len(self.pairs)
        self.note = "Click mark, align TCP manually, T: read XY"

    def handle(self, key):
        if key == ord("u"):
            if self.pixel is None and len(self.pairs) > self.retained:
                self.pairs.pop()
            self.pixel = None
            self.note = "Undo. Click next mark."
        elif key == ord("t") and self.pixel is not None:
            xy = stationary_xy(self.cfg["robot"]["ip"])
            self.pairs.append((self.pixel, xy))
            print(f"Pair {len(self.pairs)}: image_px={self.pixel}, robot_xy_m={xy}", flush=True)
            self.pixel = None
            self.note = "Recorded. Click next mark or S to save."
        elif key == ord("s"):
            if self.pixel is not None:
                raise ValueError("Pending mark. T to sample or U to clear.")
            if self.retained:
                if len(self.pairs) < self.retained + 2:
                    raise ValueError("Add an outer point and a new independent check point.")
                extra = self.pairs[self.retained:-1]
                if not any(cv2.pointPolygonTest(self.original.pixel_hull, tuple(px), False) < 0
                           for px, _ in extra):
                    raise ValueError("Add a measured point beyond the original boundary.")
            result = fit(self.cfg, self.pairs)
            if self.retained:
                # Keep the original independent measurement out of the fit as well.
                verify(self.cfg, Calibration(result))
            with self.output.open("x", encoding="utf-8") as f:
                json.dump(result, f, indent=2)
            print(f"Saved {self.output.resolve()}. Use --config with this file for preview, plan and run.")
            return True
        return False
