"""A Gazebo camera sensor as a frame source, interchangeable with PiCamera.

Subscribes to the camera's gz-transport image and camera_info topics. The
intrinsics come from camera_info (Gazebo's pinhole camera has no distortion,
so the Pi's calibration files are not used). Frames are converted to BGR so
they look the same as the Pi's.

Settings on `cfg` (defaults in Platform.py):
  SIM_CAMERA_TOPIC      image topic
  SIM_CAMERA_DELAY_S    extra latency per frame, to mimic the Pi's slow detect()
  SIM_CAMERA_RATE_HZ    max frames per second handed out (0 = all)
  SIM_CAMERA_TIMEOUT_S  how long to wait for Gazebo before giving up

gz-transport is imported inside start(); it only exists in ~/gz-harmonic.
"""

import collections
import threading
import time

import cv2
import numpy as np

from search_detect_land.camera.pi import Frame


class SimCameraError(RuntimeError):
    """Gazebo is not publishing what we need. Raised rather than flown blind."""


class SimCamera:
    def __init__(self, cfg, log=None):
        self.cfg = cfg
        self.log = log
        self.picam2 = None              # no Pi camera in the sim
        self.camera_matrix = None
        self.dist_coeffs = None
        self.camera_params = None       # [fx, fy, cx, cy], from camera_info
        self.size = None                # (w, h) Gazebo actually renders
        self._node = None
        self._cond = threading.Condition()
        self._frames = collections.deque(maxlen=64)   # (arrival_t, rgb array)
        self._last_t = 0.0              # arrival time of the last frame returned
        self._info = None

    def _say(self, msg, *a):
        (self.log.event if self.log is not None else print)(msg % a if a else msg)

    # gz-transport callbacks (run on gz's thread)
    def _on_image(self, msg):
        t = time.monotonic()
        try:
            img = _image_to_rgb(msg)
        except Exception as exc:        # never raise into gz-transport's thread
            self._say("!! SimCamera: unreadable image (%s)", exc)
            return
        with self._cond:
            self._frames.append((t, img))
            self._cond.notify_all()

    def _on_info(self, msg):
        with self._cond:
            self._info = msg
            self._cond.notify_all()

    def start(self):
        """Subscribe, wait for the intrinsics and a first frame. Returns self."""
        from gz.transport13 import Node
        from gz.msgs10.camera_info_pb2 import CameraInfo
        from gz.msgs10.image_pb2 import Image

        c = self.cfg
        topic = c.SIM_CAMERA_TOPIC
        info_topic = topic.rsplit("/", 1)[0] + "/camera_info"
        timeout = c.SIM_CAMERA_TIMEOUT_S

        self._node = Node()
        if not self._node.subscribe(Image, topic, self._on_image):
            raise SimCameraError(f"could not subscribe to {topic}")
        if not self._node.subscribe(CameraInfo, info_topic, self._on_info):
            raise SimCameraError(f"could not subscribe to {info_topic}")
        self._say("SimCamera: subscribed to %s", topic)

        deadline = time.monotonic() + timeout
        with self._cond:
            while self._info is None or not self._frames:
                left = deadline - time.monotonic()
                if left <= 0 or not self._cond.wait(left):
                    if self._info is None or not self._frames:
                        raise SimCameraError(
                            f"no {'camera_info' if self._info is None else 'image'} "
                            f"from Gazebo within {timeout:.0f}s on {topic}. Is "
                            f"Gazebo running (pixi run iris) and is the world "
                            f"playing? List topics with: pixi run gz topic -l")
            info = self._info
            h, w = self._frames[-1][1].shape[:2]

        k = list(info.intrinsics.k)
        if len(k) != 9:
            raise SimCameraError(f"camera_info has {len(k)} intrinsics, expected 9")
        self.camera_matrix = np.array(k, dtype=np.float64).reshape(3, 3)
        self.dist_coeffs = np.zeros(5)  # ideal pinhole -- nothing to undistort
        self.camera_params = [self.camera_matrix[0, 0], self.camera_matrix[1, 1],
                              self.camera_matrix[0, 2], self.camera_matrix[1, 2]]
        self.size = (w, h)
        fx = self.camera_params[0]
        self._say("SimCamera: %dx%d, fx=%.1f fy=%.1f cx=%.1f cy=%.1f "
                  "(HFOV %.1f deg), extra delay %.0f ms, rate cap %s",
                  w, h, *self.camera_params,
                  np.degrees(2 * np.arctan(w / (2 * fx))),
                  c.SIM_CAMERA_DELAY_S * 1000,
                  f"{c.SIM_CAMERA_RATE_HZ:g} Hz" if c.SIM_CAMERA_RATE_HZ > 0 else "none")
        return self

    def stop(self):
        """Stop receiving frames. Safe to call more than once."""
        if self._node is not None:
            for t in self._node.subscribed_topics():
                self._node.unsubscribe(t)
            self._node = None

    def close(self):
        self.stop()

    def _next_rgb(self):
        """Block until a new frame is due; return (t, rgb).

        Never returns the same frame twice. A frame is due once it is
        SIM_CAMERA_DELAY_S old; the newest due frame wins.
        """
        delay = self.cfg.SIM_CAMERA_DELAY_S
        rate = self.cfg.SIM_CAMERA_RATE_HZ
        earliest = self._last_t + (1.0 / rate if rate > 0 else 0.0)
        deadline = time.monotonic() + self.cfg.SIM_CAMERA_TIMEOUT_S
        with self._cond:
            while True:
                now = time.monotonic()
                due = [f for f in self._frames
                       if f[0] > self._last_t and f[0] >= earliest
                       and now - f[0] >= delay]
                if due:
                    t, img = due[-1]
                    self._last_t = t
                    return t, img
                if now >= deadline:
                    raise SimCameraError(
                        f"no new frame from Gazebo for "
                        f"{self.cfg.SIM_CAMERA_TIMEOUT_S:.0f}s -- paused or closed?")
                # Wake on a new frame or when the oldest pending one is due.
                pending = [f[0] for f in self._frames
                           if f[0] > self._last_t and f[0] >= earliest]
                wait = (min(pending) + delay - now) if pending else (deadline - now)
                self._cond.wait(max(0.001, min(wait, deadline - now)))

    def read(self, want_color=True):
        """Next frame, like PiCamera.read(). t is when it arrived from Gazebo."""
        t, rgb = self._next_rgb()
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        return Frame(gray=gray, color=bgr if want_color else None, t=t)

    def read_raw(self):
        """Next frame as BGR (no distortion in the sim)."""
        return cv2.cvtColor(self._next_rgb()[1], cv2.COLOR_RGB2BGR)

    def check_shutter_cap(self):
        return True                     # no shutter in a renderer


def _image_to_rgb(msg):
    """gz.msgs.Image (RGB_INT8) -> HxWx3 uint8 RGB array, honouring row padding."""
    from gz.msgs10 import image_pb2
    if msg.pixel_format_type != image_pb2.RGB_INT8:
        raise ValueError(f"pixel format {msg.pixel_format_type}, expected RGB_INT8 "
                         f"-- set <format>R8G8B8</format> on the camera sensor")
    w, h = msg.width, msg.height
    step = msg.step or w * 3
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if buf.size < step * h:
        raise ValueError(f"{buf.size} bytes for {w}x{h} at step {step}")
    return buf[:step * h].reshape(h, step)[:, :w * 3].reshape(h, w, 3).copy()
