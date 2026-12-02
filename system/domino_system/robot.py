from contextlib import contextmanager, suppress
import math
import time

import cv2
import numpy as np

from .scene import axis_delta, match, near


def validate_run(cfg, calibration):
    robot = cfg["robot"]
    z_min, z_max = robot["workspace_limits_m"]["z"]
    for field in ("grasp_z_m", "place_z_m", "safe_z_m", "lift_z_m"):
        if not z_min <= robot[field] <= z_max:
            raise ValueError(f"robot.{field}={robot[field]:.5f} m is outside the configured "
                             f"workspace Z range [{z_min:.5f}, {z_max:.5f}] m.")
    if not robot["ip"]:
        raise ValueError("Set robot.ip before running the UR3.")
    if robot["reference_long_axis_deg"] is None or not math.isfinite(robot["reference_long_axis_deg"]):
        raise ValueError("Set robot.reference_long_axis_deg to the taught gripper reference angle.")
    if calibration.mode == "VLM reference depth":
        raise ValueError("Set the measured domino top_z_m or load paired points before running the UR3.")
    if not 0 < robot["contact_speed_m_s"] <= robot["travel_speed_m_s"] or robot["acceleration_m_s2"] <= 0:
        raise ValueError("Invalid robot speed or acceleration.")
    minimum_lift = max(robot["grasp_z_m"], robot["place_z_m"]) + cfg["domino"]["height_m"]
    if min(robot["safe_z_m"], robot["lift_z_m"]) < minimum_lift:
        raise ValueError("Safe and lift Z need one domino height above grasp and place.")


def rotation(values):
    return cv2.Rodrigues(np.asarray(values, dtype=float).reshape(3, 1))[0]


def at_pose(actual, expected):
    if len(actual) != 6 or not np.isfinite(actual).all():
        return False
    shift = np.linalg.norm(np.asarray(actual[:3]) - expected[:3])
    angle = cv2.Rodrigues(rotation(actual[3:]) @ rotation(expected[3:]).T)[0]
    return shift <= 0.002 and np.linalg.norm(angle) <= 0.035


def contact_pose(robot, block, z, period=math.pi):
    reference = math.radians(robot["reference_long_axis_deg"])
    yaw = rotation([0, 0, axis_delta(block.angle, reference, period)])
    tcp = cv2.Rodrigues(yaw @ rotation(robot["orientation_rx_ry_rz"]))[0].ravel()
    return [float(block.x), float(block.y), z, *map(float, tcp)]


def waypoints(robot, source, target, period=math.pi):
    return (
        contact_pose(robot, source, robot["safe_z_m"], period),
        contact_pose(robot, source, robot["grasp_z_m"], period),
        contact_pose(robot, source, robot["lift_z_m"], period),
        contact_pose(robot, target, robot["safe_z_m"], period),
        contact_pose(robot, target, robot["place_z_m"], period),
    )


def check_state(receive):
    if not receive.isConnected() or receive.getRobotMode() != 7 or receive.getSafetyMode() not in {1, 2}:
        raise RuntimeError("The UR3 must be connected and running in Normal or Reduced mode.")


@contextmanager
def receive_connection(ip):
    if not ip:
        raise ValueError("Set robot.ip before reading the TCP.")
    try:
        from rtde_receive import RTDEReceiveInterface
    except ImportError as exc:
        raise RuntimeError("Install requirements-robot.txt to use UR3 RTDE.") from exc
    receive = RTDEReceiveInterface(ip)
    try:
        yield receive
    finally:
        with suppress(Exception):
            receive.disconnect()


@contextmanager
def robot_connection(robot):
    from rtde_control import RTDEControlInterface
    from rtde_io import RTDEIOInterface

    with receive_connection(robot["ip"]) as receive:
        check_state(receive)
        if not at_pose(receive.getActualTCPPose(), robot["photo_pose"]):
            raise RuntimeError("Move the robot to the configured photo_pose before running.")
        control = RTDEControlInterface(robot["ip"])
        try:
            io = RTDEIOInterface(robot["ip"])
            try:
                yield receive, control, io
            finally:
                with suppress(Exception):
                    io.disconnect()
        finally:
            with suppress(Exception):
                control.stopScript()
            with suppress(Exception):
                control.disconnect()


def check_waypoints(control, robot, points):
    limits = robot["workspace_limits_m"]
    for pose in points:
        if (len(pose) != 6 or not np.isfinite(pose).all()
                or not all(lo <= coordinate <= hi
                           for axis, coordinate in zip(("x", "y", "z"), pose)
                           for lo, hi in [limits[axis]])):
            raise RuntimeError(f"Waypoint outside configured workspace: {pose}")
        if not control.isPoseWithinSafetyLimits(pose):
            raise RuntimeError(f"Waypoint outside UR3 reach or controller limits: {pose}")


def execute(cfg, vision, planner, camera, initial, moves):
    if not moves:
        return
    robot, grip = cfg["robot"], cfg["gripper"]
    park = robot["photo_pose"]
    travel, contact = robot["travel_speed_m_s"], robot["contact_speed_m_s"]
    period = planner.period
    with robot_connection(robot) as (receive, control, io):
        check_waypoints(control, robot, [park])
        for move in moves:
            check_waypoints(control, robot, waypoints(robot, move.source, move.target, period))

        def go(pose, speed):
            check_state(receive)
            if (not control.moveL(pose, speed, robot["acceleration_m_s2"])
                    or not at_pose(receive.getActualTCPPose(), pose)):
                raise RuntimeError(f"Robot did not reach TCP target: {pose}")

        def gripper(opened):
            check_state(receive)
            level = grip["open_value"] if opened else not grip["open_value"]
            if not io.setStandardDigitalOut(grip["output"], level):
                raise RuntimeError("The UR3 rejected the gripper output.")
            time.sleep(grip["settle_s"])

        observed = vision.stable_scene(camera)
        if not match(observed, initial, period):
            raise RuntimeError("The blocks moved since planning. Run again to replan.")
        for move in moves:
            if (not near(observed[move.color], move.source, period)
                    or not planner.can_move(observed, move.color, move.target)):
                raise RuntimeError("The observed pickup or destination no longer matches the plan.")
            route = waypoints(robot, observed[move.color], move.target, period)
            check_waypoints(control, robot, route)
            print(f"Moving {move.color} to {'buffer' if move.to_buffer else 'row'}", flush=True)
            pre, pick, lift, above, place = route
            gripper(True)
            go(pre, travel)
            go(pick, contact)
            gripper(False)
            go(lift, contact)
            go(above, travel)
            go(place, contact)
            gripper(True)
            go(above, contact)
            go(park, travel)
            expected = {**observed, move.color: move.target}
            observed = vision.stable_scene(camera)
            if not match(observed, expected, period):
                raise RuntimeError(f"Camera could not verify placement of {move.color}.")
        if not match(observed, planner.targets, period):
            raise RuntimeError("Camera could not verify the finished row.")
