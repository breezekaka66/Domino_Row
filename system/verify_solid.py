"""Offline stress test for same-hue faces. Never writes calibration data."""
import cv2
import numpy as np

from test_domino import measurements, settings
from domino_system import alignment
from domino_system.scene import Vision


def simulate(vision, rng, pixel, angle, bgr, contrast):
    center = vision.calibration.xy([pixel])[0]
    corners = cv2.boxPoints((tuple(center), (.022, .020), angle))
    top = np.rint(vision.calibration.pixels(corners)).astype(np.int32)
    bottom = np.rint([640, 480] + (top - [640, 480]) * .935).astype(np.int32)
    frame = np.full(vision.shape, 155, np.uint8)
    side = tuple(int(i * (180 - contrast) / 180) for i in bgr)
    cv2.fillConvexPoly(frame, cv2.convexHull(np.vstack([top, bottom])), side)
    cv2.fillConvexPoly(frame, top, bgr)
    u, v = pixel
    roi = frame[v-110:v+110, u-110:u+110]
    blurred = cv2.GaussianBlur(roi, (5, 5), 1).astype(float)
    roi[:] = np.clip(blurred + rng.normal(0, 3, roi.shape), 0, 255).astype(np.uint8)
    return frame, center


def main():
    rng = np.random.default_rng(20261215)
    vision = Vision(alignment.fit(settings(), measurements()))
    colors = {"red": (20, 20, 180), "yellow": (20, 180, 180), "blue": (180, 25, 25)}
    for contrast in (65, 0):
        errors = []
        for color, bgr in colors.items():
            for pixel in [(220, 365), (1030, 365), (920, 710), (360, 700)]:
                for angle in range(0, 180, 15):
                    frame, center = simulate(vision, rng, pixel, angle, bgr, contrast)
                    scene, counts, _ = vision.detect(frame)
                    if any(counts[k] for k in colors if k != color) or counts[color] > 1:
                        raise RuntimeError(f"Unexpected candidates {counts} for {color}, {pixel}, {angle}")
                    if color in scene:
                        errors.append(np.linalg.norm(scene[color].xy - center) * 1000)
        print(f"Contrast {contrast}: {len(errors)}/144 accepted, max XY mm {max(errors, default=None)}")
        if (not contrast and errors) or (contrast and (len(errors) < 135 or max(errors) > 1)):
            raise RuntimeError("Review same-hue segmentation regression.")


if __name__ == "__main__":
    main()
