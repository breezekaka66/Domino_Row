"""Offline tests. Never create a real camera, RTDE connection or GUI."""
from contextlib import nullcontext
from pathlib import Path
from unittest import TestCase, mock
from tempfile import TemporaryDirectory
import io
import io as io_module
import time

import cv2
import numpy as np

from domino_system import robot, live, alignment
from domino_system.__main__ import demo_frame, main
from domino_system.camera import OpenCVCamera
from domino_system.scene import Block, Vision, load_settings
from domino_system.planner import Planner


def settings():
    return load_settings(Path(__file__).with_name("config.local.json"))


def measurements():
    return [([90, 90], [.42, .105]), ([1170, 90], [.42, -.19]),
            ([1170, 870], [.19, -.19]), ([90, 870], [.19, .105]),
            ([630, 480], [.305, -.0425])]


class Tests(TestCase):
    def setUp(self):
        self.cfg = alignment.fit(settings(), measurements())
        self.v = Vision(self.cfg)
        self.p = Planner(self.cfg, self.v.calibration)
        self.initial = {**self.p.targets, "blue": Block(.35, -.12, .15)}
        self.frame = demo_frame(self.v, self.initial)

    def test_extend_calibration(self):
        with TemporaryDirectory() as directory:
            out = Path(directory)/"extended.json"
            c = alignment.Collector(self.cfg, out, extend=True)
            c.handle(ord("u"))
            self.assertEqual(len(c.pairs), 4)
            with self.assertRaises(ValueError):
                c.handle(ord("s"))
            for px in ([1250,100],[1250,860],[1210,450]):
                c.pairs.append((px, self.v.calibration.xy([px])[0].tolist()))
            self.assertTrue(c.handle(ord("s")))
            result = load_settings(out)
            self.assertEqual(len(result["calibration"]["image_px"]), 6)
            self.assertEqual(len(self.cfg["calibration"]["image_px"]), 4)
            robot.validate_run(result, Vision(result).calibration)

    def test_expanded_trial_never_changes_real_workspace(self):
        p = self.p
        scene = {**p.targets, "yellow": Block(.32, -.18, 0)}
        workspace = p.workspace.copy()
        with self.assertRaisesRegex(ValueError, "yellow gripper outside calibration"):
            p.plan(scene)
        self.assertIn("SIMULATION ONLY", " ".join(p.trial_diagnosis(scene)))
        np.testing.assert_array_equal(workspace, p.workspace)
        with self.assertRaises(ValueError):
            p.plan(scene)
        scene["yellow"] = Block(.32, -.21, 0)
        self.assertNotIn("SIMULATION ONLY", " ".join(p.trial_diagnosis(scene)))

    def test_gate(self):
        with mock.patch("domino_system.__main__.open_camera") as camera:
            self.assertEqual(main(["--config", str(Path(__file__).with_name("config.local.json")), "run"]), 1)
            camera.assert_not_called()
        robot.validate_run(self.cfg, self.v.calibration)
        self.cfg["camera"]["index"] += 1
        with self.assertRaisesRegex(ValueError, "camera settings"):
            robot.validate_run(self.cfg, self.v.calibration)

    def test_independent(self):
        pairs = measurements()
        for invalid in (pairs[:4], pairs[:4]+[pairs[0]], pairs[:4]+[([630,480],[.32,-.04])]):
            with self.assertRaises(ValueError):
                alignment.fit(settings(), invalid)

    def test_old_projection(self):
        xy = Vision(settings()).calibration.xy([(1113,428)])[0]*1000
        np.testing.assert_allclose(xy, [313.11, -116.53], atol=.02)
        self.assertAlmostEqual(np.linalg.norm([331.6847,-145.6757]-xy), 34.56, delta=.1)

    def test_solid_edge_loss(self):
        for dims, accepted in [((.0176, .0173), True), ((.016, .015), False),
                               ((.026, .020), False)]:
            corners = cv2.boxPoints(((.32, -.04), dims, 0))
            contour = self.v.calibration.pixels(corners).astype(np.float32)
            with self.subTest(dims=dims):
                self.assertEqual(self.v._face(contour, True, False) is not None, accepted)

    def test_solid(self):
        for length, expected in ((.022,1), (.026,0), (.061,0)):
            frame = np.zeros_like(self.frame)
            corners = cv2.boxPoints(((.31, -.04),(length,.020),0))
            cv2.fillConvexPoly(frame, np.rint(self.v.calibration.pixels(corners)).astype("int32"), (255,0,0))
            self.assertEqual(self.v.detect(frame)[1]["blue"], expected)

    def test_joined_side(self):
        # Same hue on both faces, across orientations and side widths.
        for color, bgr in zip(("blue","yellow","red"), ((200,30,30),(20,200,200),(20,20,200))):
            for angle in (0, 30, 60, 90, 120, 150):
                center = (.32, -.145)
                corners = cv2.boxPoints((center, (.022,.020), angle))
                top = np.rint(self.v.calibration.pixels(corners)).astype(np.int32)
                for offset in (12, 24, 32):
                    body = cv2.convexHull(np.vstack([top, top+[-offset,3]]).astype(np.int32))
                    frame = np.zeros_like(self.frame)
                    cv2.fillConvexPoly(frame, body, tuple(n//2 for n in bgr))
                    cv2.fillConvexPoly(frame, top, bgr)
                    face, = self.v.top_faces(frame, True)[color]
                    self.assertTrue(face.split)
                    self.assertLess(np.linalg.norm(face.pose.xy-center), .0005)
                    cv2.fillConvexPoly(frame, body, bgr)
                    self.assertFalse(self.v.top_faces(frame, True)[color])

    def test_central_cap_requires_rectangular_edges(self):
        frame = np.zeros_like(self.frame)
        cv2.rectangle(frame, (596,495), (683,570), (145,120,95), -1)
        for shape in ("round", "square"):
            if shape == "round":
                cv2.circle(frame, (639,532), 35, (135,96,55), -1)
            else:
                cv2.rectangle(frame, (603,497), (676,568), (135,96,55), -1)
            faces = self.v.top_faces(frame, True)["blue"]
            self.assertEqual(len(faces), int(shape == "square"))
            if faces:
                self.assertTrue(faces[0].split)
                np.testing.assert_allclose(faces[0].pixel_center, [639.5,532.5], atol=1)

    def test_red_low_chroma_spur_on_field_frames(self):
        # 2026-12-18 field crops. Closing the red mask joined a grey table spur
        # to the top. The spur moves the outer box center by up to 7 px, so the
        # face was dropped when the scene got 4 to 8 levels darker.
        field = [([244,329],[.37130445906962506,.1629272134550302]),
                 ([201,711],[.23671938771418904,.18075031923510393]),
                 ([1036,693],[.23517963206924505,-.11941151458516715]),
                 ([1084,203],[.411868869003701,-.13895721223227503]),
                 ([557,203],[.4148874824520954,.04851350476527348]),
                 ([613,461],[.32193240910276577,.029762846798380316])]
        with mock.patch("sys.stdout", new_callable=io.StringIO):
            v = Vision(alignment.fit(settings(), field))
        for path in sorted(Path(__file__).with_name("fixtures").glob("red_spur_*.png")):
            crop = cv2.imread(str(path))
            for darker in (0, 4, 8):
                frame = np.zeros(v.shape, np.uint8)
                frame[510:610, 470:560] = cv2.subtract(crop, np.full_like(crop, darker))
                with self.subTest(frame=path.name, darker=darker):
                    face, = v.top_faces(frame, True)["red"]
                    self.assertTrue(face.split)
                    np.testing.assert_allclose(face.pixel_center, [511.8, 562.7], atol=1)

    def test_blue_cap_between_pale_and_shadowed_sides(self):
        frame = np.zeros_like(self.frame)
        cv2.rectangle(frame, (966,400), (1073,495), (80,70,58), -1)
        cv2.rectangle(frame, (966,400), (1073,475), (145,120,88), -1)
        cv2.rectangle(frame, (1000,400), (1073,475), (135,96,60), -1)
        face, = self.v.top_faces(frame, True)["blue"]
        self.assertTrue(face.split)
        np.testing.assert_allclose(face.pixel_center, [1036.5,437.5], atol=1)

    def test_blue_pale_side_same_brightness(self):
        # The pale side can have the same V as the blue cap.
        for side_x, expected in [(976, True), (1074, False)]:
            frame = np.zeros_like(self.frame)
            cv2.rectangle(frame, (side_x,400), (side_x+23,475), (135,100,85), -1)
            cv2.rectangle(frame, (1000,400), (1073,475), (135,94,55), -1)
            faces = self.v.top_faces(frame, True)["blue"]
            self.assertEqual(len(faces), int(expected))
            if expected:
                self.assertTrue(faces[0].split)
                np.testing.assert_allclose(faces[0].pixel_center, [1036.5,437.5], atol=1)

    def test_dim_split_requires_saturation_evidence(self):
        outer = np.array([[976,400],[1073,400],[1073,475],[976,475]], np.int32)
        value = np.full(self.v.shape[:2], 110, np.uint8)
        value[:,1000:] = 124
        sat = np.full_like(value, 100)
        self.assertIsNone(self.v._split_top(outer, value, sat))
        sat[:,1000:] = 175
        face = self.v._split_top(outer, value, sat)
        self.assertTrue(face.split)
        np.testing.assert_allclose(face.pixel_center, [1036.5,437.5], atol=1)
        value.fill(110)
        self.assertIsNone(self.v._split_top(outer, value, sat))

    def test_wrong_side_and_flat_block(self):
        for shift in (25, -140):
            frame = np.zeros_like(self.frame)
            cv2.rectangle(frame, (1000+min(shift,0),400), (1073+max(shift,0),475), (110,15,15), -1)
            cv2.rectangle(frame, (1000,400), (1073,475), (220,30,30), -1)
            self.assertFalse(self.v.detect(frame, annotate=True)[1]["blue"])

    def test_evidence_and_audit(self):
        with TemporaryDirectory() as folder, mock.patch("sys.stdout", new_callable=io.StringIO) as out:
            out.log = mock.Mock()
            out.log.name = str(Path(folder)/"test.log")
            live.save_evidence(self.frame, self.frame, "sample")
            raw, = Path(folder).glob("*.raw.png")
            self.assertEqual(len(list(Path(folder).glob("*.overlay.png"))), 1)
            with mock.patch("domino_system.__main__.open_camera") as camera:
                self.assertEqual(main(["--config", str(Path(__file__).with_name("config.local.json")),
                                     "audit","--pixel","1113","428","--xy-mm","331.6847","-145.6757",
                                     "--image",str(raw)]), 0)
                camera.assert_not_called()
            self.assertIn("34.562 mm", out.getvalue())
            self.assertIn("6.002 mm", out.getvalue())

    def test_camera_error(self):
        with mock.patch("cv2.VideoCapture") as constructor:
            device = constructor.return_value
            device.read.return_value = (True, np.zeros((480,640,3)))
            with self.assertRaisesRegex(RuntimeError, "640"):
                OpenCVCamera(self.cfg["camera"])
            device.release.assert_called_once()

    def test_placement_limits(self):
        from domino_system.scene import match
        expected = self.p.targets
        b = expected["blue"]
        for mm, deg, accepted in [(2.88,0,True), (2.93,0,True), (4,0,True),
                                  (4.01,0,False), (3,9,False)]:
            measured = dict(expected, blue=Block(b.x+mm/1000, b.y, b.angle+np.radians(deg)))
            self.assertEqual(robot.placement_matches(measured, expected, "blue", self.p.period), accepted)
            self.assertFalse(robot.placement_matches(measured, expected, "red", self.p.period))
            self.assertFalse(match(measured, expected, self.p.period))
            self.assertEqual(self.p.plan(measured) == [], accepted)

    def test_monitor(self):
        self.cfg["robot"].update(place_z_m=.29073, travel_speed_m_s=.055, return_speed_m_s=.075)
        camera = mock.Mock()
        camera.read.return_value = self.frame
        park = [.23,-.08,.355,2.2,-2.2,.03]
        rx, control, io = mock.Mock(), mock.Mock(), mock.Mock()
        rx.getRobotMode.return_value = 7
        rx.getSafetyMode.return_value = 1
        rx.getActualTCPPose.return_value = park
        def move(pose, speed, accel):
            time.sleep(.01)
            rx.getActualTCPPose.return_value = pose
            if pose == park:
                camera.read.return_value = demo_frame(self.v, self.p.targets)
            return True
        control.moveL.side_effect = move
        self.cfg["gripper"]["settle_s"] = 0
        start = time.monotonic()
        def key(_):
            if time.monotonic() - start > 6:
                raise TimeoutError()
            time.sleep(.005)
            return 13
        gui = dict(namedWindow=mock.DEFAULT, resizeWindow=mock.DEFAULT, setMouseCallback=mock.DEFAULT,
                   imshow=mock.DEFAULT, waitKey=key, getWindowProperty=lambda *args: 1,
                   destroyAllWindows=mock.DEFAULT)
        with mock.patch.multiple(cv2, **gui), mock.patch.object(robot, "robot_connection",
                return_value=nullcontext((rx,control,io,park))):
            live.monitor(self.v, self.p, camera, mock.Mock(), run=True)
        self.assertEqual(io.setStandardDigitalOut.call_count, 3)
        self.assertGreater(camera.read.call_count, 12)
        waypoints = [item.args[0] for item in control.moveL.call_args_list]
        self.assertEqual([item.args[1] for item in control.moveL.call_args_list],
                         [.02, .055, .02, .02, .055, .02, .02, .075, .02])
        self.assertEqual(waypoints[5][2], .29073)
        self.assertEqual(waypoints[-1], park)
        for a,b in zip(waypoints,waypoints[1:]):
            if a[:2] != b[:2]:
                self.assertEqual(a[2],b[2])
                self.assertGreaterEqual(a[2],.37198)

    def push_rig(self, frame):
        camera = mock.Mock()
        camera.read.return_value = frame
        park = [.23,-.08,.355,2.2,-2.2,.03]
        rx, control, io = mock.Mock(), mock.Mock(), mock.Mock()
        rx.getRobotMode.return_value = 7
        rx.getSafetyMode.return_value = 1
        rx.getActualTCPPose.return_value = park
        self.cfg["gripper"]["settle_s"] = 0
        return camera, park, rx, control, io

    def gui(self, keys):
        start = time.monotonic()
        def key(_):
            if time.monotonic() - start > 6:
                raise TimeoutError()
            time.sleep(.005)
            return next(keys, 13)
        return dict(namedWindow=mock.DEFAULT, resizeWindow=mock.DEFAULT, setMouseCallback=mock.DEFAULT,
                    imshow=mock.DEFAULT, waitKey=key, getWindowProperty=lambda *args: 1,
                    destroyAllWindows=mock.DEFAULT)

    def test_push_from_red_toward_yellow(self):
        camera, park, rx, control, io = self.push_rig(demo_frame(self.v, self.p.targets))
        push = robot.push_settings(self.cfg)
        def move(pose, speed, accel):
            time.sleep(.01)
            rx.getActualTCPPose.return_value = pose
            if speed == push["speed_m_s"]:
                camera.read.return_value = np.zeros_like(self.frame)
            return True
        control.moveL.side_effect = move
        with mock.patch.multiple(cv2, **self.gui(iter(()))), mock.patch.object(
                robot, "robot_connection", return_value=nullcontext((rx,control,io,park))), \
                mock.patch("sys.stdout", new_callable=io_module.StringIO) as out:
            live.monitor(self.v, self.p, camera, mock.Mock(), push=True)
        self.assertIn("All dominoes fell.", out.getvalue())
        io.setStandardDigitalOut.assert_called_once_with(self.cfg["gripper"]["output"],
                                                         self.cfg["gripper"]["open_value"])
        r = self.cfg["robot"]
        calls = control.moveL.call_args_list
        poses = [c.args[0] for c in calls]
        travel_z = max(park[2], r["safe_z_m"], r["lift_z_m"])
        self.assertEqual([c.args[1] for c in calls],
                         [r["contact_speed_m_s"], r["travel_speed_m_s"], r["contact_speed_m_s"],
                          push["speed_m_s"], r["contact_speed_m_s"],
                          r.get("return_speed_m_s", r["travel_speed_m_s"]),
                          r["contact_speed_m_s"]])
        self.assertEqual(calls[3].args[2], push["acceleration_m_s2"])
        self.assertEqual(poses[-1], park)
        red, yellow = self.p.targets["red"], self.p.targets["yellow"]
        start, end = poses[2], poses[3]
        self.assertEqual(start[2], r["grasp_z_m"])
        self.assertEqual(end[2], r["grasp_z_m"])
        np.testing.assert_allclose(start[:2], red.xy + [-push["start_back_m"], 0], atol=.0005)
        np.testing.assert_allclose(end[:2], red.xy + [push["end_past_center_m"], 0], atol=.0005)
        self.assertEqual(end[3:], start[3:])
        # Fingers face the block (=), not straddle it (| |): grasp yaw turned 90 degrees about Base Z.
        grasp = robot.contact_pose(r, red, r["grasp_z_m"], self.p.period)
        turn = cv2.Rodrigues(robot.rotation(start[3:]) @ robot.rotation(grasp[3:]).T)[0].ravel()
        np.testing.assert_allclose(np.abs(turn), [0, 0, np.pi/2], atol=1e-6)
        reach = max(self.cfg["gripper"]["half_width_m"], self.cfg["gripper"]["half_thickness_m"]) \
            + self.cfg["gripper"]["clearance_m"]
        self.assertLessEqual(end[0] + reach, yellow.x - self.cfg["domino"]["thickness_m"]/2 - .002 + .0005)
        self.assertGreaterEqual(red.x - self.cfg["domino"]["thickness_m"]/2 - (start[0] + reach), .003)
        for a, b in zip(poses, poses[1:]):
            if a[:2] != b[:2] and not (a is start and b is end):
                self.assertEqual(a[2], b[2])
                self.assertGreaterEqual(a[2], r["safe_z_m"])

    def test_push_refuses_unfinished_row(self):
        camera, park, rx, control, io = self.push_rig(self.frame)
        connection = mock.Mock(return_value=nullcontext((rx,control,io,park)))
        with mock.patch.multiple(cv2, **self.gui(iter([13, 13, 13, ord("q")]))), \
                mock.patch.object(robot, "robot_connection", connection), \
                mock.patch("sys.stdout", new_callable=io_module.StringIO) as out:
            with self.assertRaisesRegex(RuntimeError, "cancelled"):
                live.monitor(self.v, self.p, camera, mock.Mock(), push=True)
        self.assertIn("Cannot push: Row not complete", out.getvalue())
        connection.assert_not_called()
        control.moveL.assert_not_called()

    def test_push_settings(self):
        push = robot.push_settings(self.cfg)
        self.assertEqual(push["z_m"], self.cfg["robot"]["grasp_z_m"])
        for field, value in (("end_past_center_m", .0051), ("start_back_m", .033),
                             ("speed_m_s", .6), ("z_m", .2), ("acceleration_m_s2", 0),
                             ("turn_deg", 270)):
            with self.subTest(field=field):
                with self.assertRaises(ValueError):
                    robot.push_settings({**self.cfg, "push": {field: value}})
        with mock.patch("domino_system.__main__.open_camera") as camera:
            self.assertEqual(main(["--config", str(Path(__file__).with_name("config.local.json")), "push"]), 1)
            camera.assert_not_called()

    def test_cancel(self):
        feed = live.Feed(1)
        feed.close()
        with self.assertRaises(RuntimeError):
            feed.read()
        with self.assertRaises(RuntimeError):
            feed.report("move")

    def test_limits(self):
        with self.assertRaises(RuntimeError):
            robot.select_photo_pose(self.cfg, [.23,-.08,.401,2.2,-2.2,.03])
        control, io, rx = mock.Mock(), mock.Mock(), mock.Mock()
        control.isPoseWithinSafetyLimits.return_value = False
        park = self.cfg["robot"]["photo_pose"]
        with mock.patch.object(robot, "robot_connection", return_value=nullcontext((rx,control,io,park))):
            with self.assertRaisesRegex(RuntimeError, "limits"):
                robot.execute(self.cfg, self.v, self.p, live.Feed(1), self.initial, self.p.plan(self.initial))
        control.moveL.assert_not_called()
        io.setStandardDigitalOut.assert_not_called()
