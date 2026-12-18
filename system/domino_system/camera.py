from contextlib import contextmanager
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import threading

import cv2
import numpy as np


def command_path(name):
    executable = shutil.which(name)
    if executable is None:
        raise RuntimeError(f"{name} was not found. Install the ARLab camera tools or choose camera.source=opencv.")
    return executable


def discover_camera(tool, env=None):
    output = subprocess.run([tool], capture_output=True, text=True, check=True, timeout=8, env=env).stdout
    addresses = sorted(set(re.findall(r"\((\d+\.\d+\.\d+\.\d+)\)", output)))
    if len(addresses) != 1:
        raise RuntimeError(f"Found {len(addresses)} GigE cameras. Set camera.address to select one.")
    return addresses[0]


@contextmanager
def camera_tool_environment():
    bundle = getattr(sys, "_MEIPASS", None)
    if sys.platform != "win32" or bundle is None:
        yield None
        return

    from ctypes import WinError, windll

    # External camera programs need their own DLLs instead of the extracted bundle's.
    env = os.environ.copy()
    env["PATH"] = os.pathsep.join(entry for entry in env.get("PATH", "").split(os.pathsep)
                                  if not Path(entry).is_relative_to(bundle))
    set_dll_directory = windll.kernel32.SetDllDirectoryW
    if not set_dll_directory(None):
        raise WinError()
    try:
        yield env
    finally:
        set_dll_directory(bundle)


class GigECamera:
    def __init__(self, cfg, env=None):
        self.timeout = cfg["timeout_s"]
        w, h = cfg["width"], cfg["height"]
        self.shape = (h, w, 3)
        self.frame_size = 3 * h * w
        self.ready = threading.Condition()
        self.frame = None
        self.sequence = self.delivered = 0
        self.ended = False
        gst = command_path("gst-launch-1.0")
        tool = command_path("arv-tool-0.8")
        address = cfg["address"] or discover_camera(tool, env)
        command = [gst, "-q", "aravissrc", f"camera-name={address}"]
        command += ["!", f"video/x-bayer,format=gbrg,width={w},height={h}", "!",
                    "bayer2rgb", "!", "videoconvert", "!",
                    "video/x-raw,format=BGR", "!", "fdsink", "fd=1", "sync=false"]
        if (w * 3) % 4:
            raise ValueError("GigE BGR frame width must preserve GStreamer's 4-byte row alignment.")
        subprocess.run([tool, "-a", address, "control", "TriggerMode=Off",
                        f"ExposureTime={cfg['exposure_us']}", f"Gain={cfg['gain']}",
                        "PixelFormat=BayerGB8", "AcquisitionMode=Continuous"], check=True, timeout=10, env=env)
        self.process = subprocess.Popen(command, stdout=subprocess.PIPE, env=env)
        self.reader = threading.Thread(target=self._receive, daemon=True)
        self.reader.start()

    def _receive(self):
        try:
            while True:
                data = self.process.stdout.read(self.frame_size)
                if len(data) != self.frame_size:
                    break
                frame = np.frombuffer(data, dtype=np.uint8).reshape(self.shape)
                with self.ready:
                    self.frame = frame
                    self.sequence += 1
                    self.ready.notify_all()
        finally:
            with self.ready:
                self.ended = True
                self.ready.notify_all()

    def read(self):
        with self.ready:
            ready = self.ready.wait_for(lambda: self.ended or self.sequence > self.delivered,
                                        timeout=self.timeout)
            if self.ended or not ready:
                raise RuntimeError("GigE stream ended or timed out. Check GStreamer, camera, and frame settings.")
            self.delivered = self.sequence
            return self.frame

    def close(self):
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=2)
        self.reader.join(timeout=2)
        self.process.stdout.close()


class OpenCVCamera:
    def __init__(self, cfg):
        self.shape = (cfg["height"], cfg["width"], 3)
        self.index = cfg.get("index")
        if type(self.index) is not int or self.index < 0:
            raise ValueError("camera.index must be a nonnegative integer. Use cameras to test indices.")
        api = cv2.CAP_DSHOW if sys.platform == "win32" else cv2.CAP_ANY
        print(f"Opening OpenCV index {self.index}, backend {api}, requested {self.shape}", flush=True)
        self.capture = cv2.VideoCapture(self.index, api)
        try:
            if not self.capture.isOpened():
                raise RuntimeError(f"Cannot open camera index {self.index}. Check camera.index, "
                                   "The Imaging Source driver, network and other camera applications.")
            self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, cfg["width"])
            self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg["height"])
            self.read()
            print(f"Camera ready: {self.capture.getBackendName()} {self.shape}", flush=True)
        except BaseException:
            self.close()
            raise

    def read(self):
        ok, image = self.capture.read()
        if not ok or image is None:
            raise RuntimeError(f"No frame from camera {self.index}. Check cable and exclusive access.")
        if image.shape != self.shape:
            raise RuntimeError(f"Camera {self.index}: expected BGR {self.shape}, got {image.shape}. "
                               "Check camera.index and native driver format. Do not resize images.")
        return image

    def close(self):
        self.capture.release()


@contextmanager
def open_camera(cfg):
    if cfg["source"] == "gige":
        with camera_tool_environment() as env:
            camera = GigECamera(cfg, env)
    else:
        camera = OpenCVCamera(cfg)
    try:
        yield camera
    finally:
        camera.close()
