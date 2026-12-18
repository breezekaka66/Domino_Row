from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import json
import math

import cv2
import numpy as np


COLORS = ("red", "yellow", "blue")
POSITION_TOLERANCE = 0.002
PLACEMENT_TOLERANCE = 0.004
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


def near(a, b, period=math.pi, *, tolerance=POSITION_TOLERANCE):
    return (math.hypot(a.x - b.x, a.y - b.y) <= tolerance + 1e-12
            and abs(axis_delta(a.angle, b.angle, period)) <= ANGLE_TOLERANCE)


def match(a, b, period=math.pi, *, tolerance=POSITION_TOLERANCE):
    return a.keys() == b.keys() and all(
        near(a[color], b[color], period, tolerance=tolerance) for color in a)


def load_settings(path: Path):
    with path.open(encoding="utf-8-sig") as file:
        cfg = json.load(file)
    for section, fields in {
        "camera": "width height timeout_s source",
        "robot": "grasp_z_m place_z_m safe_z_m lift_z_m travel_speed_m_s contact_speed_m_s acceleration_m_s2",
        "domino": "width_m thickness_m height_m",
        "gripper": "settle_s half_width_m half_thickness_m clearance_m output open_value",
        "calibration": "image_px robot_xy_m",
    }.items():
        for key in fields.split():
            value = cfg.get(section, {}).get(key)
            if value is None or (isinstance(value, float) and not math.isfinite(value)):
                raise ValueError(f"{section}.{key} is missing, null or non-finite.")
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
        self.errors_mm = 1000 * np.linalg.norm(self.xy(pixels) - robot, axis=1)
        if np.max(self.errors_mm) > POSITION_TOLERANCE * 1000:
            raise ValueError(f"Calibration error exceeds 2 mm. Residuals (mm): {self.errors_mm.round(3)}")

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
    split: bool = False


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
        # A merged side shifts the rectangle center. Reject oversized solid silhouettes.
        if calibrated and not rim:
            excess = np.array([long, short]) - expected
            # Color masks lose edge pixels. Allow up to 22% shrinkage while
            # retaining the upper bound against merged side faces.
            if (excess < -.22 * expected).any() or np.maximum(excess, 0).sum() > .003:
                return None
        if width < height:
            angle += 90
        return TopFace(contour, raw_center,
                       Block(*center, axis_delta(math.radians(angle), 0, self.period)), rim)

    def _refine_rectangle(self, face):
        """Fit four supported edges in the rectified top plane, ignoring corners."""
        points = self.calibration.xy(face.contour)
        angle = face.pose.angle
        axes = np.array([[math.cos(angle), -math.sin(angle)],
                         [math.sin(angle), math.cos(angle)]])
        local = (points - face.pose.xy) @ axes
        half = np.max(np.abs(local), axis=0)
        slopes = []
        edges = []
        for axis in (0, 1):
            for sign in (-1, 1):
                # Require observations along the middle of each edge.
                keep = ((sign * local[:, axis] > half[axis] - .002)
                        & (np.abs(local[:, 1-axis]) < .8 * half[1-axis]))
                side = local[keep]
                if len(side) < 4 or np.ptp(side[:, 1-axis]) < half[1-axis]:
                    return face
                dx, dy = cv2.fitLine(side.astype(np.float32) * 1000,
                                    cv2.DIST_HUBER, 0, .01, .01).ravel()[:2]
                slopes.append(axis_delta(math.atan2(dy, dx), 0 if axis else math.pi/2))
                edges.append(points[keep])
        correction = float(np.median(slopes))
        if max(abs(s - correction) for s in slopes) > math.radians(8):
            return face
        angle += correction
        axes = np.array([[math.cos(angle), -math.sin(angle)],
                         [math.sin(angle), math.cos(angle)]])
        bounds = [np.median(edge @ axes[:, i//2]) for i, edge in enumerate(edges)]
        x0, x1, y0, y1 = bounds
        corners = np.array([[x0,y0], [x1,y0], [x1,y1], [x0,y1]]) @ axes.T
        pixels = self.calibration.pixels(corners).astype(np.float32)
        fit = self._face(pixels, True, False)
        if (fit is None or np.linalg.norm(fit.pose.xy - face.pose.xy) > .001
                or abs(axis_delta(fit.pose.angle, face.pose.angle, self.period)) > math.radians(5)):
            return face
        return TopFace(face.contour, tuple(self.calibration.pixels([fit.pose.xy])[0]),
                       fit.pose, False, True)

    def _split_top(self, outer, value, saturation=None, *, chroma=False, core=False):
        """Separate same-hue faces using chroma or brightness within the silhouette."""
        x, y, w, h = cv2.boundingRect(outer)
        center, dims, _ = cv2.minAreaRect(outer)
        radial = np.subtract(center, self.cfg["calibration"]["principal_px"])
        distance = np.linalg.norm(radial)
        if (distance < 80 and not chroma) or min(dims) < 12 or max(dims) > 1.85 * min(dims):
            return None
        inside = np.zeros((h, w), np.uint8)
        cv2.drawContours(inside, [outer], -1, 255, -1, offset=(-x, -y))
        channel = value[y:y+h, x:x+w]
        if chroma:
            # S * V / 255 recovers max(B,G,R) - min(B,G,R). A pale side
            # and a dark side can have very different V but both low chroma.
            channel = cv2.multiply(saturation[y:y+h, x:x+w], channel, scale=1/255)
        roi = cv2.medianBlur(channel, 5)
        interior = cv2.erode(inside, np.ones((5, 5), np.uint8),
                             borderType=cv2.BORDER_CONSTANT, borderValue=0) != 0
        sample = roi[interior]
        if sample.size < 100:
            return None
        cut, _ = cv2.threshold(sample, 0, 255, cv2.THRESH_BINARY | cv2.THRESH_OTSU)
        dark, light = sample[sample <= cut], sample[sample > cut]
        # A mask closed across a few stray background pixels can grow a
        # narrow spur. It shifts the box but barely changes the area centroid.
        fringe = (chroma and len(dark) >= 3 and len(light) >= .88 * sample.size
                  and light.mean() - dark.mean() >= max(25, 6 * light.std()))
        if not fringe and min(len(dark), len(light)) < .04 * sample.size:
            return None
        contrast = light.mean() - dark.mean()
        noise = max(dark.std(), light.std())
        sat_roi = None
        require_quad = False
        if chroma:
            if len(light) <= len(dark) or contrast < 16:
                return None
            # The side can include both shadow and background. A broad
            # secondary distribution needs a tight, rectangular main peak.
            if contrast < 2.5 * noise:
                if contrast < max(1.6 * noise, 4 * light.std()):
                    return None
                require_quad = True
        elif saturation is not None:
            sat_roi = cv2.medianBlur(saturation[y:y+h, x:x+w], 5)
        if not chroma and contrast < max(15, 3 * noise):
            # A dim edge can still have a clear saturation change across
            # the same boundary. Require both cues for borderline contrast.
            if sat_roi is None or contrast < max(12, 2.5 * noise):
                return None
            sat = sat_roi[interior]
            s0, s1 = sat[sample <= cut], sat[sample > cut]
            if abs(np.median(s1) - np.median(s0)) < max(35, 2 * max(s0.std(), s1.std())):
                return None
        # The top must dominate the silhouette and lie farther from the optical
        # center than the visible side. Never invent a cut from size alone.
        if core:
            # A pale side can sit above the first cut when the other side
            # is in shadow. Retry the high-chroma core with all geometry gates.
            high_cut = .82 * np.percentile(sample, 75)
            if not chroma or high_cut <= cut:
                return None
            cut = high_cut
        region = (roi > cut) if len(light) > len(dark) else (roi <= cut)
        # Measure direction on the two brightness regions before trimming
        # low-saturation background pixels from the fitted top.
        def centroid(mask):
            m = cv2.moments(mask)
            return np.array([m["m10"], m["m01"]]) / m["m00"]

        shift = centroid(inside * region) - centroid(inside)
        magnitude = np.linalg.norm(shift)
        # Near the optical axis a few noisy border pixels can outweigh the
        # visible side. Only trust a compact, well supported quadrilateral.
        central = chroma and distance < 150 and magnitude < 5
        fringe = fringe and magnitude < 2
        if distance < 80 or magnitude < 2 or shift @ radial < .65 * distance * magnitude:
            if not fringe and (not central or contrast < max(20, 4 * light.std())):
                return None
            require_quad = True
        if sat_roi is not None:
            region &= sat_roi >= .35 * np.median(sat_roi[interior & region])
        # Remove thin bright fringes around the darker side before fitting.
        cap_mask = cv2.morphologyEx(inside * region, cv2.MORPH_OPEN,
                                    cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7)),
                                    borderType=cv2.BORDER_CONSTANT, borderValue=0)
        parts, _ = cv2.findContours(cap_mask, cv2.RETR_EXTERNAL,
                                    cv2.CHAIN_APPROX_NONE, offset=(x, y))
        if not parts:
            return None
        cap = max(parts, key=cv2.contourArea)
        if not (.80 if fringe else .52) <= cv2.contourArea(cap) / cv2.contourArea(outer) <= .95:
            return None
        face = self._face(cap, True, False)
        if face is None:
            return None
        offset = np.subtract(face.pixel_center, center)
        if require_quad:
            quad = cv2.approxPolyDP(cap, .035 * cv2.arcLength(cap, True), True)
            if (len(quad) != 4 or not cv2.isContourConvex(quad)
                    or cv2.contourArea(cap) < .88 * np.prod(cv2.minAreaRect(cap)[1])):
                return None
            if fringe:
                # The spur moves the outer box center by several pixels from
                # frame to frame, but the area centroid stays on the top.
                moments = cv2.moments(outer)
                mass = np.array([moments["m10"], moments["m01"]]) / moments["m00"]
                if np.linalg.norm(np.subtract(face.pixel_center, mass)) > 3:
                    return None
            elif central and np.linalg.norm(offset) > 6:
                return None
        if offset @ radial <= 0 and not ((central or fringe) and require_quad):
            return None
        return self._refine_rectangle(TopFace(cap, face.pixel_center, face.pose, False, True))

    def _faces_for_mask(self, mask, calibrated, value=None, rejected=None, saturation=None):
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
                if not caps and calibrated and value is not None:
                    # Check for a merged side even if the overall size just
                    # passes. Otherwise the center jumps as edge pixels change.
                    if saturation is not None:
                        face = self._split_top(outer, value, saturation, chroma=True) or face
                    if face is None:
                        face = self._split_top(outer, value, saturation)
                    if face is None and saturation is not None:
                        face = self._split_top(outer, value, saturation, chroma=True, core=True)
                if face is not None:
                    candidates.append(face)
                    break
            else:
                if rejected is not None:
                    rejected.append(outer)
        return candidates

    def top_faces(self, frame, calibrated, rejected=None):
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
            discarded = rejected.setdefault(color, []) if rejected is not None else None
            faces[color] = self._faces_for_mask(mask, calibrated, hsv[:, :, 2], discarded, hsv[:, :, 1])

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
        rejected = {} if annotate else None
        faces = self.top_faces(frame, calibrated=True, rejected=rejected)
        if view is not None:
            for contours in rejected.values():
                cv2.drawContours(view, contours, -1, (140, 140, 140), 1)
        for color, candidates in faces.items():
            if view is not None:
                for face in candidates:
                    cv2.drawContours(view, [face.contour], -1, ink[color], 2)
                    point = tuple(map(int, face.pixel_center))
                    cv2.drawMarker(view, point, ink[color], cv2.MARKER_CROSS, 16, 2)
                    for pen, weight in [((20,20,20),4), (ink[color],2)]:
                        method = "rim" if face.rim else "split" if face.split else "solid"
                        cv2.putText(view, f"{color} {method}", (point[0]+12, point[1]-12), cv2.FONT_HERSHEY_SIMPLEX,
                                    0.62, pen, weight, cv2.LINE_AA)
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
