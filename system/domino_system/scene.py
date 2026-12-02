from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import json
import math

import cv2
import numpy as np


COLORS = ("red", "yellow", "blue")
POSITION_TOLERANCE = 0.002
ANGLE_TOLERANCE = math.radians(8)


@dataclass(frozen=True)
class Block:
    x: float
    y: float
    angle: float

    @property
    def xy(self):
        return np.array([self.x, self.y])


def axis_period(cfg):
    return math.pi / 2 if cfg["domino"].get("allow_quarter_turn", False) else math.pi


def axis_delta(angle, reference, period=math.pi):
    return math.remainder(angle - reference, period)


def near(a, b, period=math.pi):
    return (math.hypot(a.x - b.x, a.y - b.y) <= POSITION_TOLERANCE
            and abs(axis_delta(a.angle, b.angle, period)) <= ANGLE_TOLERANCE)


def match(a, b, period=math.pi):
    return a.keys() == b.keys() and all(near(a[color], b[color], period) for color in a)


def load_settings(path: Path):
    with path.open(encoding="utf-8-sig") as file:
        cfg = json.load(file)
    if sorted(cfg["row"]["order"]) != sorted(COLORS):
        raise ValueError("row.order must contain red, yellow and blue exactly once.")
    camera, vision, block = (cfg[key] for key in ("camera", "vision", "domino"))
    if camera["source"] not in {"gige", "opencv"}:
        raise ValueError("camera.source must be gige or opencv.")
    if camera["timeout_s"] <= 0 or min(camera["width"], camera["height"]) < 2:
        raise ValueError("Camera dimensions and timeout must be positive.")
    if not 0 < block["thickness_m"] < min(block["width_m"], block["height_m"]):
        raise ValueError("Domino width and height must exceed its thickness.")
    if not 0 < vision["size_tolerance"] < 0.5 or vision["min_area_px"] <= 0:
        raise ValueError("Invalid vision size tolerance or minimum contour area.")
    if not 0 < vision.get("min_top_aspect", block["thickness_m"] / block["width_m"] * 0.8) <= 1:
        raise ValueError("vision.min_top_aspect must be between zero and one.")
    if not block["thickness_m"] < cfg["row"]["spacing_m"] < block["height_m"]:
        raise ValueError("Row center spacing must be between domino thickness and height.")
    if not all(math.isfinite(x) for point in ("origin_xy_m", "buffer_xy_m")
               for x in cfg["row"][point]) or not math.isfinite(cfg["row"]["direction_deg"]):
        raise ValueError("Row coordinates must be finite.")
    grip = cfg["gripper"]
    if (grip["half_width_m"] < block["width_m"] / 2
            or grip["half_thickness_m"] < block["thickness_m"] / 2
            or not 0 <= grip["output"] <= 7 or grip["settle_s"] < 0 or grip["clearance_m"] < 0):
        raise ValueError("Invalid gripper dimensions, output, or timing.")
    return cfg


class Calibration:
    def __init__(self, cfg):
        spec = cfg["calibration"]
        w, h = cfg["camera"]["width"], cfg["camera"]["height"]
        pixels = np.asarray(spec["image_px"], dtype=float)
        robot = np.asarray(spec["robot_xy_m"], dtype=float)
        if pixels.size or robot.size:
            if (pixels.ndim != 2 or pixels.shape[1] != 2
                    or pixels.shape != robot.shape or len(pixels) < 4):
                raise ValueError("Provide at least four paired image_px and robot_xy_m points.")
            self.mode = "paired points"
        else:
            pixels = np.asarray([[0, 0], [w - 1, 0], [w - 1, h - 1], [0, h - 1]], dtype=float)
            robot = self._reference_xy(spec, pixels)
            self.mode = "measured top plane" if spec["top_z_m"] is not None else "VLM reference depth"
        if (not np.isfinite(pixels).all() or not np.isfinite(robot).all()
                or (pixels < 0).any() or (pixels >= [w, h]).any()):
            raise ValueError("Invalid calibration coordinates or pixels outside the camera frame.")
        self.pixel_hull = cv2.convexHull(pixels.astype(np.float32))
        self.workspace = cv2.convexHull(robot.astype(np.float32))
        if min(len(self.pixel_hull), len(self.workspace)) < 4:
            raise ValueError("Calibration needs four corners spanning the work area.")
        self.transform, _ = cv2.findHomography(pixels, robot)
        if self.transform is None or not np.isfinite(self.transform).all():
            raise ValueError("The image-to-robot mapping could not be fitted.")
        denominator = self.pixel_hull[:, 0, :] @ self.transform[2, :2] + self.transform[2, 2]
        if (np.abs(denominator) < 1e-8).any() or not (denominator * denominator[0] > 0).all():
            raise ValueError("The calibration has a singularity inside the work area.")
        if np.max(np.linalg.norm(self.xy(pixels) - robot, axis=1)) > POSITION_TOLERANCE:
            raise ValueError("Calibration error exceeds 2 mm at a supplied point.")

    @staticmethod
    def _reference_xy(spec, pixels):
        xf = np.asarray(spec["camera_to_base_mm"], dtype=float)
        raster = (pixels - spec["principal_px"]) * spec["pixel_factor_mm"] / spec["focal_length_mm"]
        rays = np.column_stack((raster, np.ones(len(pixels)))) @ xf[:3, :3].T
        depth = spec["reference_depth_mm"]
        if spec["top_z_m"] is not None:
            depth = (spec["top_z_m"] * 1000 - xf[2, 3]) / rays[:, 2]
        if not np.isfinite(depth).all() or (np.asarray(depth) <= 0).any():
            raise ValueError("The requested top plane is outside the camera rays.")
        xyz = rays * np.broadcast_to(depth, (len(rays),))[:, None] + xf[:3, 3]
        return xyz[:, :2] / 1000

    def xy(self, points):
        return cv2.perspectiveTransform(np.asarray(points, dtype=float).reshape(-1, 1, 2),
                                        self.transform).reshape(-1, 2)

    def pixels(self, points):
        return cv2.perspectiveTransform(np.asarray(points, dtype=float).reshape(-1, 1, 2),
                                        np.linalg.inv(self.transform)).reshape(-1, 2)


@dataclass(frozen=True)
class TopFace:
    contour: np.ndarray
    pixel_center: tuple[float, float]
    pose: Block
    rim: bool


class Vision:
    def __init__(self, cfg):
        self.cfg = cfg
        self.calibration = Calibration(cfg)
        self.rim_kernel = np.ones((7, 7), dtype=np.uint8)
        self.period = axis_period(cfg)
        camera = cfg["camera"]
        self.shape = (camera["height"], camera["width"], 3)

    def _face(self, contour, calibrated, rim):
        spec = self.cfg["vision"]
        dims = self.cfg["domino"]
        expected = np.array([dims["width_m"], dims["thickness_m"]])
        minimum_aspect = spec.get("min_top_aspect", expected[1] / expected[0] * 0.8)
        raw_center = cv2.minAreaRect(contour)[0]
        if calibrated and cv2.pointPolygonTest(self.calibration.pixel_hull, raw_center, False) < 0:
            return None
        geometry = self.calibration.xy(contour).astype(np.float32) if calibrated else contour
        center, (width, height), angle = cv2.minAreaRect(geometry)
        long, short = sorted((width, height), reverse=True)
        if (long <= 0 or short < minimum_aspect * long
                or cv2.contourArea(geometry) < 0.75 * width * height):
            return None
        if calibrated and (np.abs([long, short] - expected) > expected * spec["size_tolerance"]).any():
            return None
        if width < height:
            angle += 90
        return TopFace(contour, raw_center,
                       Block(*center, axis_delta(math.radians(angle), 0, self.period)), rim)

    def _faces_for_mask(self, mask, calibrated):
        # Avoid opening the mask because the paper rim can be only a few pixels wide.
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.rim_kernel)
        contours, hierarchy = cv2.findContours(mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
        if hierarchy is None:
            return []
        parents = hierarchy[0, :, 3]
        candidates = []
        for index in np.flatnonzero(parents == -1):
            outer = contours[index]
            area = cv2.contourArea(outer)
            x, y, w, h = cv2.boundingRect(outer)
            if (area < self.cfg["vision"]["min_area_px"] or x == 0 or y == 0
                    or x + w == mask.shape[1] or y + h == mask.shape[0]):
                continue
            caps = [contours[child] for child in np.flatnonzero(parents == index)
                    if cv2.contourArea(contours[child]) >= 0.35 * area]
            # An end face seen at the tip of a lying block is small relative to its colored body.
            shapes = sorted(caps, key=cv2.contourArea, reverse=True) if caps else [outer]
            for shape in shapes:
                face = self._face(shape, calibrated, bool(caps))
                if face is not None:
                    candidates.append(face)
                    break
        return candidates

    def top_faces(self, frame, calibrated):
        spec = self.cfg["vision"]
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        code = cv2.COLOR_RGB2YCrCb if spec["legacy_rgb_to_ycrcb"] else cv2.COLOR_BGR2YCrCb
        legacy = cv2.cvtColor(frame, code) if calibrated else None
        faces = {}
        for color in COLORS:
            mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
            for low, high in spec.get("thresholds_hsv", {}).get(color, []):
                mask |= cv2.inRange(hsv, np.array(low, np.uint8), np.array(high, np.uint8))
            if legacy is not None:
                low, high = (np.array(limit, np.uint8) for limit in spec["thresholds_ycrcb"][color])
                mask |= cv2.inRange(legacy, low, high)
            faces[color] = self._faces_for_mask(mask, calibrated)

        # A wood color can overlap another color band under some lighting.
        # The surrounding colored rim takes precedence over a solid patch inside its cap.
        enclosed = [(color, face.contour) for color, items in faces.items() for face in items if face.rim]
        return {color: [face for face in items if face.rim or not any(
                    other != color and cv2.pointPolygonTest(cap, face.pixel_center, False) >= 0
                    for other, cap in enclosed)] for color, items in faces.items()}

    def detect(self, frame, annotate=False):
        if frame.shape != self.shape:
            raise ValueError(f"Expected a BGR frame of {self.shape[1]}×{self.shape[0]}, got {frame.shape}.")
        scene, counts = {}, {}
        view = frame.copy() if annotate else None
        ink = {"red": (40, 90, 255), "yellow": (0, 225, 255), "blue": (255, 175, 75)}
        for color, candidates in self.top_faces(frame, calibrated=True).items():
            if view is not None:
                for face in candidates:
                    cv2.drawContours(view, [face.contour], -1, ink[color], 2)
                    point = tuple(map(int, face.pixel_center))
                    cv2.putText(view, color, point, cv2.FONT_HERSHEY_SIMPLEX, 0.55, ink[color], 2)
            counts[color] = len(candidates)
            if len(candidates) == 1:
                scene[color] = candidates[0].pose
        return scene, counts, view

    def stable_scene(self, camera):
        anchor = None
        stable = 0
        for _ in range(24):
            scene, counts, _ = self.detect(camera.read())
            if len(scene) != len(COLORS):
                anchor, stable = None, 0
            elif anchor is None or not match(anchor, scene, self.period):
                anchor, stable = scene, 1
            else:
                stable += 1
                if stable == 4:
                    return scene
        raise RuntimeError(f"Camera scene did not stabilize with one upright domino per color ({counts}).")
