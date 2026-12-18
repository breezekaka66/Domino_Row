from contextlib import contextmanager, suppress
import math
import time

import cv2
import numpy as np

from .scene import PLACEMENT_TOLERANCE, POSITION_TOLERANCE, axis_delta, match, near


def minimum_lift_z(cfg):
    robot = cfg["robot"]
    return max(robot["grasp_z_m"], robot["place_z_m"]) + cfg["domino"]["height_m"]


def validate_run(cfg, calibration):
    robot = cfg["robot"]
    for field, length in (("orientation_rx_ry_rz", 3), ("photo_pose", 6)):
        values = np.asarray(robot.get(field), dtype=float)
        if values.shape != (length,) or not np.isfinite(values).all():
            raise ValueError(f"robot.{field} needs {length} finite values.")
    if not isinstance(robot.get("use_current_photo_pose", False), bool):
        raise ValueError("robot.use_current_photo_pose must be true or false.")
    z_min, z_max = robot["workspace_limits_m"]["z"]
    for field in ("grasp_z_m", "place_z_m", "safe_z_m", "lift_z_m"):
        if not z_min <= robot[field] <= z_max:
            raise ValueError(f"robot.{field}={robot[field]:.5f} m is outside the configured "
                             f"workspace Z range [{z_min:.5f}, {z_max:.5f}] m.")
    if not robot["ip"]:
        raise ValueError("Set robot.ip before running the UR3.")
    if robot["reference_long_axis_deg"] is None or not math.isfinite(robot["reference_long_axis_deg"]):
        raise ValueError("Set robot.reference_long_axis_deg to the taught gripper reference angle.")
    if calibration.mode != "paired points":
        raise ValueError("This camera needs measured XY calibration. Set calibration.image_px and "
                         "calibration.robot_xy_m from at least four matched top-plane points before running. Use calibrate first.")
    from .alignment import verify
    verify(cfg, calibration)
    return_speed = robot.get("return_speed_m_s", robot["travel_speed_m_s"])
    if not math.isfinite(return_speed) or return_speed <= 0:
        raise ValueError("Invalid robot return speed.")
    if not 0 < robot["contact_speed_m_s"] <= robot["travel_speed_m_s"] or robot["acceleration_m_s2"] <= 0:
        raise ValueError("Invalid robot speed or acceleration.")
    if min(robot["safe_z_m"], robot["lift_z_m"]) < minimum_lift_z(cfg):
        raise ValueError("Safe and lift Z need one domino height above grasp and place.")


def rotation(values):
    return cv2.Rodrigues(np.asarray(values, dtype=float).reshape(3, 1))[0]


def at_pose(actual, expected):
    if len(actual) != 6 or not np.isfinite(actual).all():
        return False
    shift = np.linalg.norm(np.asarray(actual[:3]) - expected[:3])
    angle = cv2.Rodrigues(rotation(actual[3:]) @ rotation(expected[3:]).T)[0]
    return shift <= 0.002 and np.linalg.norm(angle) <= 0.035


def contact_pose(robot, block, z, period=math.pi, turn=0.0):
    reference = math.radians(robot["reference_long_axis_deg"])
    angle = axis_delta(block.angle, reference, period)
    if turn:
        # Turn after the quarter-turn wrap, otherwise 90 degrees wraps back to the grasp yaw.
        # The two-finger gripper is symmetric under 180 degrees.
        angle = axis_delta(angle + turn, 0, math.pi)
    yaw = rotation([0, 0, angle])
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
    if not receive.isConnected():
        raise RuntimeError("UR3 RTDE Receive disconnected.")
    mode, safety = receive.getRobotMode(), receive.getSafetyMode()
    if mode != 7 or safety not in {1, 2}:
        raise RuntimeError(f"UR3 robot mode {mode}, safety mode {safety}. Expected 7 and 1 or 2.")


@contextmanager
def receive_connection(ip):
    if not ip:
        raise ValueError("Set robot.ip before reading the TCP.")
    try:
        from rtde_receive import RTDEReceiveInterface
    except ImportError as exc:
        raise RuntimeError("Install requirements-robot.txt to use UR3 RTDE.") from exc
    print(f"Connecting RTDE Receive: {ip}", flush=True)
    receive = RTDEReceiveInterface(ip)
    try:
        yield receive
    finally:
        with suppress(Exception):
            receive.disconnect()


def check_workspace(robot, pose):
    limits = robot["workspace_limits_m"]
    if (len(pose) != 6 or not np.isfinite(pose).all()
            or not all(lo <= coordinate <= hi
                       for axis, coordinate in zip(("x", "y", "z"), pose)
                       for lo, hi in [limits[axis]])):
        raise RuntimeError(f"Waypoint outside configured workspace: {pose}")


def select_photo_pose(cfg, actual):
    robot = cfg["robot"]
    taught = robot["photo_pose"]
    if at_pose(actual, taught):
        return taught
    if robot.get("use_current_photo_pose") is not True:
        raise RuntimeError("Move the robot to the configured photo_pose before running. Use calibrate first.")

    park = list(actual)
    check_workspace(robot, park)
    minimum_z = minimum_lift_z(cfg)
    if park[2] < minimum_z:
        raise RuntimeError(f"Current TCP Z is {park[2]:.5f} m. Raise it to at least "
                           f"{minimum_z:.5f} m in a clear area or use the taught photo_pose.")
    return park


@contextmanager
def robot_connection(cfg):
    from rtde_control import RTDEControlInterface
    from rtde_io import RTDEIOInterface

    robot = cfg["robot"]
    with receive_connection(robot["ip"]) as receive:
        check_state(receive)
        park = select_photo_pose(cfg, receive.getActualTCPPose())
        control = RTDEControlInterface(robot["ip"])
        try:
            io = RTDEIOInterface(robot["ip"])
            try:
                yield receive, control, io, park
            finally:
                with suppress(Exception):
                    io.disconnect()
        finally:
            with suppress(Exception):
                control.stopScript()
            with suppress(Exception):
                control.disconnect()


def check_waypoints(control, robot, points):
    for pose in points:
        check_workspace(robot, pose)
        if not control.isPoseWithinSafetyLimits(pose):
            raise RuntimeError(f"Waypoint outside UR3 reach or controller limits: {pose}")


PUSH_DEFAULTS = {"z_m": None, "start_back_m": 0.045, "end_past_center_m": 0.005,
                 "speed_m_s": 0.125, "acceleration_m_s2": 0.75, "turn_deg": 90.0}


def push_settings(cfg):
    """Return push settings. The gripper must stay out of the next slot."""
    robot, block, grip = cfg["robot"], cfg["domino"], cfg["gripper"]
    push = {**PUSH_DEFAULTS, **(cfg.get("push") or {})}
    if push["z_m"] is None:
        push["z_m"] = robot["grasp_z_m"]
    values = [push[k] for k in ("z_m", "start_back_m", "end_past_center_m", "speed_m_s",
                                "acceleration_m_s2", "turn_deg")]
    if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in values):
        raise ValueError("push settings must be finite numbers.")
    reach = max(grip["half_width_m"], grip["half_thickness_m"]) + grip["clearance_m"]
    lowest = min(robot["grasp_z_m"], robot["place_z_m"])
    if not lowest <= push["z_m"] <= robot["grasp_z_m"] + block["height_m"] / 2:
        raise ValueError(f"push.z_m={push['z_m']:.5f} m must be between {lowest:.5f} m and half a "
                         "domino above the grasp height.")
    if push["start_back_m"] < reach + block["thickness_m"] / 2 + 0.003:
        raise ValueError("push.start_back_m must keep the gripper footprint clear of red while descending.")
    limit = cfg["row"]["spacing_m"] - block["thickness_m"] / 2 - reach - 0.002
    if not -push["start_back_m"] < push["end_past_center_m"] <= limit + 1e-9:
        raise ValueError(f"push.end_past_center_m must be at most {limit*1000:.1f} mm so the gripper "
                         "stays 2 mm before the next domino.")
    if not 0 < push["speed_m_s"] <= 0.5 or not 0 < push["acceleration_m_s2"] <= 2.0:
        raise ValueError("push speed must be in (0, 0.5] m/s and acceleration in (0, 2] m/s².")
    if not -180 <= push["turn_deg"] <= 180:
        raise ValueError("push.turn_deg must be between -180 and 180 degrees.")
    return push


def push_route(cfg, planner, red, travel_z):
    """Poses above start, start, end and above end along the row from red to its neighbor."""
    push = push_settings(cfg)
    order = cfg["row"]["order"]
    first, second = (planner.targets[c].xy for c in order[:2])
    direction = (second - first) / np.linalg.norm(second - first)
    robot = cfg["robot"]
    poses = []
    for distance, z in ((-push["start_back_m"], travel_z), (-push["start_back_m"], push["z_m"]),
                        (push["end_past_center_m"], push["z_m"]), (push["end_past_center_m"], travel_z)):
        x, y = red.xy + distance * direction
        poses.append(contact_pose(robot, type(red)(x, y, red.angle), z, planner.period,
                                  math.radians(push["turn_deg"])))
    return poses


def placement_matches(observed, expected, moved, period):
    # Only the released block is compared to a new destination. Other
    # blocks must still match their previous measurements within 2 mm.
    return observed.keys() == expected.keys() and all(
        near(observed[color], target, period,
             tolerance=PLACEMENT_TOLERANCE if color == moved else POSITION_TOLERANCE)
        for color, target in expected.items())


def motion(cfg, receive, control, io, report, check_feed):
    robot, grip = cfg["robot"], cfg["gripper"]

    def go(pose, speed, acceleration=None):
        report("moveL XYZ mm " + " ".join(f"{x*1000:.2f}" for x in pose[:3]))
        check_state(receive)
        check_feed()
        if (not control.moveL(pose, speed, acceleration or robot["acceleration_m_s2"])
                or not at_pose(receive.getActualTCPPose(), pose)):
            raise RuntimeError(f"Robot did not reach TCP target: {pose}")

    def gripper(opened):
        report("Gripper OPEN" if opened else "Gripper CLOSE")
        check_state(receive)
        level = grip["open_value"] if opened else not grip["open_value"]
        check_feed()
        if not io.setStandardDigitalOut(grip["output"], level):
            raise RuntimeError("The UR3 rejected the gripper output.")
        time.sleep(grip["settle_s"])

    return go, gripper


def travel_height(cfg, park):
    """Raise an adaptive photo pose to the travel height before any level move."""
    robot = cfg["robot"]
    if park == robot["photo_pose"]:
        return park, robot["safe_z_m"]
    travel_z = max(park[2], robot["safe_z_m"], robot["lift_z_m"])
    return [*park[:2], travel_z, *park[3:]], travel_z


def row_complete(planner, scene):
    return match(scene, planner.targets, planner.period, tolerance=PLACEMENT_TOLERANCE)


def push_row(cfg, vision, planner, camera, approved):
    """Push the first row domino toward the second with the gripper open, then return."""
    robot = cfg["robot"]
    push = push_settings(cfg)
    first = cfg["row"]["order"][0]
    report = getattr(camera, "report", print)
    check_feed = getattr(camera, "check", lambda: None)
    report("Checking UR3 connection, start pose and push path")
    with robot_connection(cfg) as (receive, control, io, park):
        above_park, travel_z = travel_height(cfg, park)
        if above_park != park:
            print(f"Using current TCP as return pose: {[round(value, 6) for value in park]}", flush=True)
        route = push_route(cfg, planner, approved[first], travel_z)
        check_waypoints(control, robot, [park, above_park, *route])
        go, gripper = motion(cfg, receive, control, io, report, check_feed)
        observed = vision.stable_scene(camera)
        if not match(observed, approved, planner.period) or not row_complete(planner, observed):
            raise RuntimeError("The row is not complete or moved after confirmation. Nothing was pushed.")
        if not at_pose(receive.getActualTCPPose(), park):
            raise RuntimeError("The TCP moved after the start pose was sampled. Stop jogging and run again.")
        route = push_route(cfg, planner, observed[first], travel_z)
        check_waypoints(control, robot, route)
        above_start, start, end, above_end = route
        contact = robot["contact_speed_m_s"]
        if above_park != park:
            go(above_park, contact)
        go(above_start, robot["travel_speed_m_s"])
        gripper(True)
        go(start, contact)
        report(f"Pushing {first} toward {cfg['row']['order'][1]}")
        go(end, push["speed_m_s"], push["acceleration_m_s2"])
        go(above_end, contact)
        level = above_end[2] == above_park[2]
        go(above_park, robot.get("return_speed_m_s", robot["travel_speed_m_s"]) if level
           else robot["travel_speed_m_s"])
        if above_park != park:
            go(park, contact)


def execute(cfg, vision, planner, camera, initial, moves):
    if not moves:
        return
    robot, grip = cfg["robot"], cfg["gripper"]
    travel, contact = robot["travel_speed_m_s"], robot["contact_speed_m_s"]
    return_speed = robot.get("return_speed_m_s", travel)
    period = planner.period
    report = getattr(camera, "report", print)
    check_feed = getattr(camera, "check", lambda: None)
    report("Checking UR3 connection, start pose and waypoints")
    with robot_connection(cfg) as (receive, control, io, park):
        route_settings = robot
        above_park = park
        adaptive = park != robot["photo_pose"]
        if adaptive:
            print(f"Using current TCP as photo pose: {[round(value, 6) for value in park]}", flush=True)
            travel_z = max(park[2], robot["safe_z_m"], robot["lift_z_m"])
            above_park = [*park[:2], travel_z, *park[3:]]
            route_settings = {**robot, "safe_z_m": travel_z, "lift_z_m": travel_z}
        check_waypoints(control, robot, [park])
        if above_park != park:
            check_waypoints(control, robot, [above_park])
        for move in moves:
            check_waypoints(control, robot, waypoints(route_settings, move.source, move.target, period))
        go, gripper = motion(cfg, receive, control, io, report, check_feed)

        observed = vision.stable_scene(camera)
        if not match(observed, initial, period):
            raise RuntimeError("The blocks moved since planning. Run again to replan.")
        if not at_pose(receive.getActualTCPPose(), park):
            raise RuntimeError("The TCP moved after the photo pose was sampled. Stop jogging and run again.")
        for move in moves:
            if (not near(observed[move.color], move.source, period)
                    or not planner.can_move(observed, move.color, move.target)):
                raise RuntimeError("The observed pickup or destination no longer matches the plan.")
            route = waypoints(route_settings, observed[move.color], move.target, period)
            check_waypoints(control, robot, route)
            report(f"Moving {move.color} to {'buffer' if move.to_buffer else 'row'}")
            pre, pick, lift, above, place = route
            if above_park != park:
                go(above_park, contact)
            gripper(True)
            go(pre, travel)
            go(pick, contact)
            gripper(False)
            go(lift, contact)
            go(above, travel)
            go(place, contact)
            gripper(True)
            go(above, contact)
            # A taught park can be below travel height. Only accelerate level returns.
            go(above_park, return_speed if above[2] == above_park[2] else travel)
            if above_park != park:
                go(park, contact)
            report(f"Verifying {move.color} after placement")
            expected = {**observed, move.color: move.target}
            observed = vision.stable_scene(camera)
            if not placement_matches(observed, expected, move.color, period):
                errors = {c: round(float(1000*np.linalg.norm(observed[c].xy - p.xy)), 2)
                          for c, p in expected.items()}
                raise RuntimeError(f"Placement verification failed for {move.color}. "
                                   f"XY errors mm {errors}. Check angles and top centers.")
        if not match(observed, planner.targets, period, tolerance=PLACEMENT_TOLERANCE):
            raise RuntimeError("Camera could not verify the finished row.")
