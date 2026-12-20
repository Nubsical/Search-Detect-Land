"""The Pi Camera Module 3 (IMX708) as a frame source.

Handles calibration, undistortion and the Picamera2 setup. Settings
(CAM_RES, exposure, focus, ...) are read from `cfg` when start() runs, so
apply flight.toml / --sim overrides first. See docs/camera.md for why each
setting has the value it does.

    cam = PiCamera(settings, log).start()
    f = cam.read(want_color=True)      # f.gray, f.color, f.t
    cam.stop()

picamera2 is imported inside start(), so this module imports fine off the Pi.
"""

import pickle
import time
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

# Written by tools/CalibrateCamera.py.
CALIBRATION_DIR = Path(__file__).resolve().parents[3] / "resources" / "calibration"


@dataclass
class Frame:
    """One captured frame, already undistorted."""
    gray: np.ndarray            # what the detector runs on; always present
    color: "np.ndarray | None"  # BGR for overlays; None unless want_color=True
    t: float                    # time.monotonic() when the capture returned


class NumpyCompatUnpickler(pickle.Unpickler):
    """Loads pickles saved by numpy 2 (numpy._core) on numpy 1 (numpy.core)."""

    def find_class(self, module, name):
        if module.startswith("numpy._core"):
            module = module.replace("numpy._core", "numpy.core", 1)
        return super().find_class(module, name)


def load_compat_pickle(path):
    with open(path, "rb") as f:
        return NumpyCompatUnpickler(f).load()


def load_calibration(calibration_dir=CALIBRATION_DIR):
    """Load the calibration pickles and return (matrix, dist, camera_params)."""
    calibration_dir = Path(calibration_dir)
    camera_matrix = load_compat_pickle(calibration_dir / "cameraMatrix.pkl")
    dist_coeffs = load_compat_pickle(calibration_dir / "dist.pkl")
    camera_params = [camera_matrix[0][0], camera_matrix[1][1],
                     camera_matrix[0][2], camera_matrix[1][2]]
    return camera_matrix, dist_coeffs, camera_params


def build_undistort_maps(camera_matrix, dist_coeffs, size):
    """Precompute undistort maps for `size` (w, h), reused by cv2.remap.

    Much cheaper per frame than cv2.undistort(), which rebuilds them each call.
    """
    map1, map2 = cv2.initUndistortRectifyMap(
        camera_matrix, dist_coeffs, None, camera_matrix, tuple(size), cv2.CV_16SC2)
    return map1, map2


class PiCamera:
    """The flight camera. `cfg` is any object with the camera settings
    as attributes (normally the settings module).

    `picam2` is exposed for tools that need the raw camera; mission code
    should not need it.
    """

    def __init__(self, cfg, log=None, calibration_dir=CALIBRATION_DIR):
        self.cfg = cfg
        self.log = log
        self.camera_matrix, self.dist_coeffs, self.camera_params = \
            load_calibration(calibration_dir)
        self.picam2 = None
        self._map1 = self._map2 = None

    def _say(self, msg, *a):
        (self.log.event if self.log is not None else print)(msg % a if a else msg)

    def start(self):
        """Configure and start the camera. Returns self.

        Full-FOV binned readout (SENSOR_MODE) scaled to CAM_RES, continuous
        autofocus, and auto-exposure biased short and away from clipping the
        white tag. See docs/camera.md.
        """
        from picamera2 import Picamera2   # Pi only

        c = self.cfg
        self._map1, self._map2 = build_undistort_maps(
            self.camera_matrix, self.dist_coeffs, c.CAM_RES)

        picam2 = Picamera2()
        config = picam2.create_preview_configuration(
            main={"size": c.CAM_RES, "format": "RGB888"},
            raw={"size": c.SENSOR_MODE},   # must be a native full-FOV mode
        )
        picam2.configure(config)
        picam2.start()
        # libcamera enum values:
        #   AfMode: 0=Manual 1=Auto 2=Continuous  | AfSpeed: 0=Normal 1=Fast
        #   AeExposureMode: 0=Normal 1=Short 2=Long
        #   AeConstraintMode: 0=Normal 1=Highlight 2=Shadows 3=Custom
        controls = {
            "AfMode": c.AF_MODE,
            "AfSpeed": 1,          # fast
            "AeEnable": True,
            "AeExposureMode": 1,   # short: less motion blur
            "AeConstraintMode": c.AE_CONSTRAINT_MODE,
            "ExposureValue": float(c.EXPOSURE_VALUE),
        }
        if c.AF_MODE == 0:
            controls["LensPosition"] = c.LENS_POSITION
        if c.MANUAL_EXPOSURE_US > 0:
            # AE off: shutter and gain pinned (AE-only controls dropped).
            controls["AeEnable"] = False
            controls.pop("AeConstraintMode", None)
            controls.pop("ExposureValue", None)
            controls["ExposureTime"] = int(c.MANUAL_EXPOSURE_US)
            controls["AnalogueGain"] = c.MANUAL_GAIN
        elif c.MAX_EXPOSURE_US > 0:
            # AE on, shutter capped via the frame duration (sensor may clamp it).
            controls["FrameDurationLimits"] = (100, int(c.MAX_EXPOSURE_US))
        picam2.set_controls(controls)
        self.picam2 = picam2
        self.check_shutter_cap()
        return self

    def stop(self):
        """Stop streaming. Safe to call more than once, or before start()."""
        if self.picam2 is not None:
            self.picam2.stop()

    def close(self):
        """Stop and release the camera entirely."""
        if self.picam2 is not None:
            self.picam2.stop()
            self.picam2.close()
            self.picam2 = None

    def read(self, want_color=True):
        """Capture and undistort one frame. color is None unless want_color."""
        raw = self.picam2.capture_array()
        t = time.monotonic()
        gray = cv2.cvtColor(raw, cv2.COLOR_BGR2GRAY)
        gray = cv2.remap(gray, self._map1, self._map2, cv2.INTER_LINEAR)
        color = (cv2.remap(raw, self._map1, self._map2, cv2.INTER_LINEAR)
                 if want_color else None)
        return Frame(gray=gray, color=color, t=t)

    def read_raw(self):
        """One frame without undistortion (for calibration)."""
        return self.picam2.capture_array()

    def check_shutter_cap(self):
        """Log whether MAX_EXPOSURE_US actually took effect.

        The sensor silently clamps FrameDurationLimits to its minimum frame
        time, so a cap below that does nothing. Returns False in that case.
        """
        c = self.cfg
        if c.MANUAL_EXPOSURE_US > 0:
            self._say("Shutter PINNED at %d us (AE off) -- always takes effect.",
                      c.MANUAL_EXPOSURE_US)
            return True
        if c.MAX_EXPOSURE_US <= 0:
            return True
        try:
            lo, _hi = self.picam2.camera_controls["FrameDurationLimits"][:2]
        except Exception:
            return True         # limits not published
        if lo is None:
            return True
        if c.MAX_EXPOSURE_US >= lo:
            self._say("Shutter cap %d us is within this mode's %d us minimum "
                      "frame time -- the cap is REAL.", c.MAX_EXPOSURE_US, lo)
            return True
        self._say("!! MAX_EXPOSURE_US=%d us is BELOW this mode's minimum frame "
                  "time of %d us, so it was clamped and is doing NOTHING. "
                  "Auto-exposure can still run out to %.1f ms and the tag will "
                  "smear whenever the quad moves. Pin the shutter instead: "
                  "MANUAL_EXPOSURE_US (or --manual-exposure-us) ALWAYS takes "
                  "effect.", c.MAX_EXPOSURE_US, lo, lo / 1000.0)
        return False
