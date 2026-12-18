from collections import deque
from copy import copy
from dataclasses import dataclass
import math

import cv2
import numpy as np

from .scene import Block, COLORS, PLACEMENT_TOLERANCE, axis_period, match, near


@dataclass(frozen=True)
class Move:
    color: str
    source: Block
    target: Block
    to_buffer: bool


def rect(block, width, thickness):
    return ((float(block.x), float(block.y)), (float(width), float(thickness)),
            math.degrees(block.angle))


class Planner:
    def __init__(self, cfg, calibration):
        row = cfg["row"]
        self.block = cfg["domino"]
        self.gripper = cfg["gripper"]
        self.period = axis_period(cfg)
        self.quarter_turn = self.period == math.pi / 2
        self.workspace = calibration.workspace
        bounds = cfg["robot"]["workspace_limits_m"]
        self.bounds = np.array([bounds["x"], bounds["y"]], dtype=float)
        yaw = math.radians(row["direction_deg"])
        offset = row["spacing_m"] * np.array([math.cos(yaw), math.sin(yaw)])
        origin = np.asarray(row["origin_xy_m"], dtype=float)
        self.targets = {color: Block(*(origin + i * offset), yaw + math.pi / 2)
                        for i, color in enumerate(row["order"])}
        self.buffer = Block(*row["buffer_xy_m"], yaw + math.pi / 2)

    def tool_footprint(self, block):
        margin = self.gripper["clearance_m"]
        along = self.gripper["half_width_m"] + margin
        across = self.gripper["half_thickness_m"] + margin
        if self.quarter_turn:
            along = across = max(along, across)
        return rect(block, 2 * along, 2 * across)

    def tool_fits(self, footprint):
        corners = cv2.boxPoints(footprint)
        return bool((corners >= self.bounds[:, 0]).all() and (corners <= self.bounds[:, 1]).all()
                    and all(cv2.pointPolygonTest(self.workspace, tuple(map(float, point)), False) >= 0
                            for point in corners))

    def overhang(self, block):
        """Return excess in mm beyond measured hull and robot limits separately."""
        corners = cv2.boxPoints(self.tool_footprint(block))
        hull = min(cv2.pointPolygonTest(self.workspace, tuple(map(float, p)), True)
                   for p in corners)
        limits = min((corners - self.bounds[:, 0]).min(), (self.bounds[:, 1] - corners).min())
        return max(0., -1000*hull), max(0., -1000*limits)

    def trial_diagnosis(self, scene):
        """04 only. Never return moves or change the calibrated planner."""
        extra = []
        lines = []
        for color, block in scene.items():
            hull, limits = self.overhang(block)
            if limits:
                lines.append(f"{color} gripper outside robot limits by {limits:.1f} mm")
            if hull:
                lines.append(f"{color} gripper outside calibration by {hull:.1f} mm")
                extra.append(cv2.boxPoints(self.tool_footprint(block)))
        if extra:
            trial = copy(self)
            trial.workspace = cv2.convexHull(np.vstack([self.workspace.reshape(-1, 2), *extra]))
            try:
                moves = trial.plan(scene)
            except ValueError:
                lines.append("Extending calibration alone would not resolve the conflict.")
            else:
                order = " > ".join(m.color + (" buffer" if m.to_buffer else " row") for m in moves)
                lines.append(f"SIMULATION ONLY with extended area: {order}. Not valid for run.")
        return lines

    def can_move(self, scene, color, target):
        pick, place = (self.tool_footprint(p) for p in (scene[color], target))
        if not self.tool_fits(pick) or not self.tool_fits(place):
            return False
        for other, block in scene.items():
            if other == color:
                continue
            width = self.block["width_m"]
            thickness = width if self.quarter_turn else self.block["thickness_m"]
            body = rect(block, width, thickness)
            if any(cv2.rotatedRectangleIntersection(pose, body)[0] != cv2.INTERSECT_NONE
                   for pose in (pick, place)):
                return False
        return True

    def plan(self, initial):
        if set(initial) != set(COLORS):
            raise ValueError("Planning requires exactly one upright domino per color.")
        if any(not self.tool_fits(self.tool_footprint(pose)) for pose in self.targets.values()):
            raise ValueError("A row slot is outside the workspace for the gripper.")
        start = (0, 0, 0)
        queue = deque([(start, initial, [])])
        visited = {start}
        while queue:
            state, scene, path = queue.popleft()
            if match(scene, self.targets, self.period, tolerance=PLACEMENT_TOLERANCE):
                return path
            for slot in (1, 2):
                for i, color in enumerate(COLORS):
                    target = self.targets[color] if slot == 1 else self.buffer
                    if (state[i] == slot or near(scene[color], target, self.period)
                            or not self.can_move(scene, color, target)):
                        continue
                    next_state = state[:i] + (slot,) + state[i + 1:]
                    if next_state in visited:
                        continue
                    visited.add(next_state)
                    step = Move(color, scene[color], target, to_buffer=slot == 2)
                    queue.append((next_state, {**scene, color: target}, [*path, step]))
        for color, block in initial.items():
            hull, limits = self.overhang(block)
            if limits:
                raise ValueError(f"{color} gripper outside robot limits by {limits:.1f} mm")
            if hull:
                raise ValueError(f"{color} gripper outside calibration by {hull:.1f} mm")
        raise ValueError("No clear sequence. Check block separation, row spacing, and buffer position.")
