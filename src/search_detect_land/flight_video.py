"""Record the annotated camera view to an .mp4 next to the run's .log/.csv.

The cv2 preview window needs a display, which a plain SSH session doesn't
have, so flights record the overlay instead and you watch it afterwards.

Frames are downscaled before encoding (it runs inside the control loop), and
any failure disables recording instead of raising. The video stays real-time:
frames are dropped or repeated so one second of video is one second of flight,
whatever the loop rate.
"""

import time
from pathlib import Path

import cv2

# Tried in order. MJPG/.avi is a (much larger) fallback for OpenCV builds
# without an mp4 encoder.
CODECS = (("mp4v", ".mp4"), ("MJPG", ".avi"))

# Most duplicate frames one write() may add to catch up after a stall.
MAX_CATCHUP_S = 2.0


class VideoRecorder:
    """Writes annotated frames to a video file, real-time paced.

    The file opens on the first frame, once the output size is known.
    """

    def __init__(self, stem, fps=10.0, width=960, log=None):
        self._stem = Path(stem)         # path WITHOUT extension; codec picks it
        self.fps = float(fps)
        self.width = int(width)
        self._log = log
        self._writer = None
        self._size = None               # (w, h) the file was opened with
        self.path = None                # set once a codec opens
        self._t0 = None                 # monotonic time of the first frame
        self._slots = 0                 # position on the fixed-rate timeline
        self._frames = 0                # frames actually written
        self._dead = False              # gave up; stop trying

    # -- internals ------------------------------------------------------
    def _note(self, msg, *args):
        if self._log is not None:
            self._log.event(msg, *args)
        else:
            print(msg % args if args else msg)

    def _scale(self, frame):
        h, w = frame.shape[:2]
        if not self.width or w <= self.width:
            return frame
        s = self.width / float(w)
        # Several encoders reject odd sizes.
        size = (max(2, int(w * s) // 2 * 2), max(2, int(h * s) // 2 * 2))
        return cv2.resize(frame, size, interpolation=cv2.INTER_AREA)

    def _open(self, frame):
        h, w = frame.shape[:2]
        for fourcc, ext in CODECS:
            path = self._stem.with_suffix(ext)
            writer = cv2.VideoWriter(str(path),
                                     cv2.VideoWriter_fourcc(*fourcc),
                                     self.fps, (w, h))
            if writer.isOpened():
                self._writer, self.path, self._size = writer, path, (w, h)
                self._note("Recording annotated video -> %s (%dx%d @ %.1f fps, "
                           "%s)", path.name, w, h, self.fps, fourcc)
                return True
            writer.release()
        self._dead = True
        self._note("!! No usable video codec (tried %s) -- running without a "
                   "recording.", ", ".join(c for c, _ in CODECS))
        return False

    # -- api ------------------------------------------------------------
    def write(self, frame):
        """Add one annotated frame. Never raises."""
        if self._dead or frame is None:
            return
        try:
            frame = self._scale(frame)
            if self._writer is None:
                if not self._open(frame):
                    return
                self._t0 = time.monotonic()
            if (frame.shape[1], frame.shape[0]) != self._size:
                frame = cv2.resize(frame, self._size)   # camera mode changed?

            # Where this frame belongs on the real-time timeline.
            slot = int((time.monotonic() - self._t0) * self.fps) + 1
            if slot <= self._slots:
                return          # loop is ahead of the file rate: drop it
            pad = min(slot - self._slots, max(1, int(self.fps * MAX_CATCHUP_S)))
            for _ in range(pad):
                self._writer.write(frame)
                self._frames += 1
            # After a long stall, skip ahead rather than pad the whole gap.
            self._slots = slot
        except Exception as exc:      # a bad frame must not end the flight
            self._dead = True
            self._note("!! Video recording failed (%s) -- continuing without "
                       "it.", exc)

    def close(self):
        if self._writer is None:
            return
        try:
            self._writer.release()
        except Exception:
            pass
        self._writer = None
        self._note("Video: %s (%d frames, %.1f s)", self.path.name,
                   self._frames, self._frames / self.fps)


def open_video(log, fps=10.0, width=960):
    """Start a recorder named to match `log`'s .log/.csv pair."""
    return VideoRecorder(log.video_stem, fps=fps, width=width, log=log)


# Overlay helpers shared by every script's recording.
def draw_status(frame, lines, org=(10, 24), color=(255, 255, 255), scale=0.6):
    """Draw lines of outlined status text, top-left."""
    x, y = org
    step = int(28 * scale / 0.6)
    for i, line in enumerate(lines):
        pos = (x, y + i * step)
        cv2.putText(frame, line, pos, cv2.FONT_HERSHEY_SIMPLEX, scale,
                    (0, 0, 0), 4, cv2.LINE_AA)          # outline for contrast
        cv2.putText(frame, line, pos, cv2.FONT_HERSHEY_SIMPLEX, scale,
                    color, 1, cv2.LINE_AA)


def draw_crosshair(frame, color=(200, 200, 200), size=20):
    """Mark the image centre."""
    cx, cy = frame.shape[1] // 2, frame.shape[0] // 2
    cv2.line(frame, (cx - size, cy), (cx + size, cy), color, 1)
    cv2.line(frame, (cx, cy - size), (cx, cy + size), color, 1)
