"""
PiCamera -- the Pi Camera Module 3 (IMX708) as a frame source.

Everything camera-specific lives here: the calibration pickles, the undistort
maps, the Picamera2 configuration (sensor mode, autofocus, exposure) and the
shutter-cap check. The flight scripts only ever see what `read()` returns:

    cam = PiCamera(L, log).start()
    detector.detect(..., camera_params=cam.camera_params, ...)
    f = cam.read(want_color=draw)      # f.gray, f.color, f.t
    ...
    cam.stop()

The SETTINGS are not here. CAM_RES, SENSOR_MODE, MAX_EXPOSURE_US, AF_MODE and
the rest stay in LandOnAprilTag.py, with the reasoning next to each one, and
this class reads them from whatever `cfg` it is given (normally the
LandOnAprilTag module) when `start()` runs. That ordering matters: flight.toml
(FlightConfig) and WatchAprilTag's flags override those constants ON THAT
MODULE, so they must be applied before `start()` -- exactly as they had to be
applied before the old `L.open_camera()`.

picamera2 is imported inside `start()`, not at the top, so this module (and the
flight scripts that import it) can be imported on a machine without a Pi
camera -- a PC running the simulator, or a unit test.
"""

import pickle
import time
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

# <project root>/resources/calibration -- written by CalibrateCamera.py.
CALIBRATION_DIR = Path(__file__).resolve().parents[3] / "resources" / "calibration"


@dataclass
class Frame:
    """One captured frame, already undistorted."""
    gray: np.ndarray            # what the detector runs on; always present
    color: "np.ndarray | None"  # BGR for overlays; None unless want_color=True
    t: float                    # time.monotonic() when the capture returned


# ----------------------------------------------------------------------
# Calibration (numpy _core -> core shim, from testing/AprilTagTesting_2)
# ----------------------------------------------------------------------
class NumpyCompatUnpickler(pickle.Unpickler):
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
    """
    Precompute fixed-point remap tables ONCE for `size` (w, h) -- CAM_RES.

    cv2.undistort() rebuilds these maps on every single call, which is wasteful
    at these resolutions. We build them once here and reuse them with cv2.remap
    in PiCamera.read -- much cheaper per frame, which is what lets the Pi 5 run
    the detector at full resolution.
    """
    map1, map2 = cv2.initUndistortRectifyMap(
        camera_matrix, dist_coeffs, None, camera_matrix, tuple(size), cv2.CV_16SC2)
    return map1, map2


# ----------------------------------------------------------------------
# The camera
# ----------------------------------------------------------------------
class PiCamera:
    """
    The flight camera. `cfg` is any object carrying the camera constants as
    attributes -- in practice the LandOnAprilTag module (`L`, or
    `sys.modules[__name__]` from inside it).

    Calibration is loaded in the constructor; the camera itself opens in
    `start()`. `picam2` is exposed for the few tools that need the raw camera
    (WatchAprilTag's metadata, CalibrateCamera's focus lock and raw frames);
    flight code should not touch it.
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

    # ---- lifecycle ----
    def start(self):
        """
        Start the Pi Camera Module 3 (IMX708) in a full-FOV binned mode.

        - raw = SENSOR_MODE selects the binned FULL-field-of-view readout (fast,
          low-noise), and main = CAM_RES is what we actually process. Keeping
          raw a native full-FOV mode is what keeps the lens calibration valid.
        - format RGB888 gives a 3-channel array so cv2.cvtColor(..., BGR2GRAY)
          works.
        - Camera Module 3 has phase-detect autofocus, and our subject distance
          changes hugely from high altitude down to touchdown, so we run
          CONTINUOUS autofocus by default (AF_MODE) rather than a fixed focus
          that would only be sharp at one height.
        - AeExposureMode=Short biases the auto-exposure toward short shutter
          times, and MAX_EXPOSURE_US puts an actual ceiling on it -- both fight
          the motion blur that stops a tag decoding while the quad moves. This
          module has an IR-cut filter, so dim light hurts more than it did on
          the NoIR -- IR illumination will NOT help any more; if it
          underexposes, raise MAX_EXPOSURE_US (accepting blur) or fly it in
          better light.
        - AeConstraintMode=Highlight + a NEGATIVE ExposureValue stop the white
          tag from clipping. Left to itself AE meters the ground to mid-grey and
          the paper saturates, which erases the black border and with it the
          quad. The frames will look too dark to a human; that is the point.

        See the MAX_EXPOSURE_US / MANUAL_EXPOSURE_US / AF_MODE and
        AE_CONSTRAINT_MODE / EXPOSURE_VALUE blocks in LandOnAprilTag.py for the
        blur and clipping knobs; WatchAprilTag.py exposes them as flags and
        prints the exposure, gain and clipped-pixel fraction the camera
        ACTUALLY produced, which is how you check a setting took effect.

        Returns self, so `cam = PiCamera(L, log).start()` works.
        """
        from picamera2 import Picamera2   # only on the Pi; see module docstring

        c = self.cfg
        self._map1, self._map2 = build_undistort_maps(
            self.camera_matrix, self.dist_coeffs, c.CAM_RES)

        picam2 = Picamera2()
        config = picam2.create_preview_configuration(
            main={"size": c.CAM_RES, "format": "RGB888"},
            raw={"size": c.SENSOR_MODE},   # full-FOV binned readout; keep it native
        )
        picam2.configure(config)
        picam2.start()
        # Integer enum values (avoids importing libcamera):
        #   AfMode: 0=Manual 1=Auto 2=Continuous  | AfSpeed: 0=Normal 1=Fast
        #   AeExposureMode: 0=Normal 1=Short 2=Long
        #   AeConstraintMode: 0=Normal 1=Highlight 2=Shadows 3=Custom
        controls = {
            "AfMode": c.AF_MODE,   # continuous by default (tracks changing altitude)
            "AfSpeed": 1,          # fast
            "AeEnable": True,
            "AeExposureMode": 1,   # prefer short exposures -> less motion blur
            # Keep the white tag off the top of the scale -- see AE_CONSTRAINT_MODE.
            "AeConstraintMode": c.AE_CONSTRAINT_MODE,
            "ExposureValue": float(c.EXPOSURE_VALUE),
        }
        if c.AF_MODE == 0:
            controls["LensPosition"] = c.LENS_POSITION
        if c.MANUAL_EXPOSURE_US > 0:
            # Hard cap: AE off, shutter and gain pinned. No adaptation to light.
            # AeConstraintMode/ExposureValue only steer AE, so drop them rather
            # than leave dead controls set -- with AE off, MANUAL_GAIN is the
            # clipping knob (lower it if the tag blows out).
            controls["AeEnable"] = False
            controls.pop("AeConstraintMode", None)
            controls.pop("ExposureValue", None)
            controls["ExposureTime"] = int(c.MANUAL_EXPOSURE_US)
            controls["AnalogueGain"] = c.MANUAL_GAIN
        elif c.MAX_EXPOSURE_US > 0:
            # Soft cap: AE stays on but cannot expose longer than a frame lasts,
            # so capping the frame duration caps the shutter. The sensor clamps
            # this to its own minimum frame time, hence "cap, not guarantee".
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

    # ---- frames ----
    def read(self, want_color=True):
        """
        Capture one frame, undistort via the precomputed maps, return a Frame.

        Gray is always undistorted (the detector needs it). The color frame is
        only remapped when want_color is True (i.e. there is an overlay to draw,
        for a preview window OR a recording); runs with neither skip that work
        and get color=None.
        """
        raw = self.picam2.capture_array()
        t = time.monotonic()
        gray = cv2.cvtColor(raw, cv2.COLOR_BGR2GRAY)
        gray = cv2.remap(gray, self._map1, self._map2, cv2.INTER_LINEAR)
        color = (cv2.remap(raw, self._map1, self._map2, cv2.INTER_LINEAR)
                 if want_color else None)
        return Frame(gray=gray, color=color, t=t)

    def read_raw(self):
        """One frame exactly as the camera produced it -- NOT undistorted.

        Only for CalibrateCamera, which must see the lens distortion it is
        about to measure.
        """
        return self.picam2.capture_array()

    # ---- diagnostics ----
    def check_shutter_cap(self):
        """Say out loud whether MAX_EXPOSURE_US is a real cap or a no-op.

        This is the trap the MAX_EXPOSURE_US comment warns about, and it is
        silent: FrameDurationLimits cannot go below the sensor mode's own
        minimum frame time, so asking for 8 ms in a mode that reads out in
        ~18 ms is accepted, clamped, and changes NOTHING -- while the constant
        sitting in the file says the shutter is capped at 8 ms. Every frame is
        then exposed up to ~18 ms and smears whenever the quad moves.

        picam2.camera_controls carries the ACHIEVABLE (min, max) for each
        control in the configured mode, so we can just look instead of
        guessing. Reports and returns True when the cap is real, False when it
        was silently clamped.

        Never raises: a camera stack that does not publish the limits is a
        reason to stay quiet, not a reason to stop a flight.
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
            return True         # limits not published -- nothing to check against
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
