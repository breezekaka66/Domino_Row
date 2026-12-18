"""Exercise the actual Tk controls with no physical I/O or visible window."""
from contextlib import nullcontext
from pathlib import Path
from shutil import copy
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase, mock
import time
import tkinter as tk

from test_domino import settings, measurements, Vision, Planner, demo_frame, alignment, Block
from domino_system.panel import Panel, review_issue


class PanelTests(TestCase):
    def setUp(self):
        self.temp = TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = tk.Tk()
        self.root.withdraw()
        self.addCleanup(self.root.destroy)
        copy(Path(__file__).with_name("config.local.json"), Path(self.temp.name)/"config.json")
        self.panel = Panel(self.root, self.temp.name)
        self.panel.screen.winfo_width = lambda: 855
        self.panel.screen.winfo_height = lambda: 480

    def wait_for(self, check):
        deadline = time.monotonic()+8
        while not check():
            self.root.update()
            if time.monotonic()>deadline:
                self.panel.stop()
                self.fail(self.panel.log.get("1.0","end"))
            time.sleep(.003)

    def test_review_issue(self):
        scene = {c: Block(.31, -.04, 0) for c in ("red", "yellow", "blue")}
        self.assertIsNone(review_issue(scene, scene, 1.57, .1))
        self.assertIn("延遲", review_issue(scene, scene, 1.57, .46))
        self.assertIn("紅牌", review_issue(scene, dict(scene, red=Block(.315, -.04, 0)), 1.57, .1))
        self.assertIn("黃牌", review_issue(scene, dict(scene, yellow=Block(.31, -.04, .2)), 1.57, .1))

    def test_panel_flow(self):
        p = self.panel
        self.assertEqual(p.buttons["run"]["state"], "disabled")
        pairs = measurements()
        cfg = alignment.fit(settings(), pairs)
        v = Vision(cfg)
        planner = Planner(cfg, v.calibration)
        scene = {**planner.targets, "blue": Block(.35, -.12, .15)}
        camera = mock.Mock()
        camera.read.return_value = demo_frame(v, scene)
        with mock.patch("domino_system.__main__.open_camera", return_value=nullcontext(camera)), \
             mock.patch.object(alignment, "stationary_xy", side_effect=[xy for _,xy in pairs]), \
             mock.patch("domino_system.live.execute") as execute:
            p.buttons["calibrate"].invoke()
            for point, _ in pairs:
                self.wait_for(lambda: p.buttons["p"]["state"] == "normal")
                p.click(SimpleNamespace(x=point[0]//2,y=point[1]//2))
                self.wait_for(lambda: p.buttons["t"]["state"]=="normal")
                p.buttons["t"].invoke()
            self.wait_for(lambda: p.buttons["s"]["state"]=="normal")
            p.buttons["s"].invoke()
            self.wait_for(lambda: not p.mode)
            self.assertEqual(p.config, p.output)
            self.assertEqual(p.buttons["run"]["state"],"normal")
            p.buttons["run"].invoke()
            self.wait_for(lambda: p.buttons["arm"]["state"]=="normal")
            p.confirm(None)
            execute.assert_not_called()
            p.buttons["arm"].invoke()
            execute.assert_not_called()
            camera.read.return_value = camera.read.return_value * 0
            self.wait_for(lambda: not p.armed and not p.ready)
            self.assertEqual(p.buttons["arm"]["state"], "disabled")
            p.confirm(None)
            execute.assert_not_called()
            camera.read.return_value = demo_frame(v, scene)
            self.wait_for(lambda: p.buttons["arm"]["state"]=="normal")
            self.assertEqual(p.streak, 4)
            self.assertIn("核對取消", p.log.get("1.0", "end"))
            p.buttons["arm"].invoke()
            p.confirm(None)
            self.wait_for(lambda: not p.mode)
            execute.assert_called_once()
            self.assertTrue(list(p.logs.glob("*.raw.png")))
            calibrated = p.config
            p.change_camera(2)
            self.assertNotEqual(p.config, calibrated)
            self.assertTrue(calibrated.is_file())
            self.assertEqual(p.buttons["run"]["state"], "disabled")
