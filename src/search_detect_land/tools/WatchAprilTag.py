"""Watch what the camera sees while you fly manually. Sends no flight commands.

Only listens to the FC and looks at the camera, so it's safe to run in any
mode while hand-flying. Writes the usual logs/WatchAprilTag_<stamp>.log/.csv/
.mp4 (detections with altitude, per-frame exposure/gain/clip%/smear) and
prints a summary on exit, including the greatest range the tag decoded at.
Detections also go to the GCS as STATUSTEXT (--no-gcs-text to turn off).

    python3 tools/WatchAprilTag.py                    # record, no window over SSH
    python3 tools/WatchAprilTag.py --no-mavlink       # camera only, no FC
    python3 tools/WatchAprilTag.py --quad-sigma 0.0 --tag-size 0.20
    python3 tools/WatchAprilTag.py --ev -2            # stop the tag clipping

Flags override the detector/camera settings for this run only. TAG_SIZE must
be the real printed size, or every distance is scaled wrong.

Troubleshooting a tag that's in frame but not decoding: docs/tools.md.
"""

import argparse
import math
import sys
import time
from pathlib import Path

import cv2

from search_detect_land.old_missions import LandOnAprilTag as L
from search_detect_land import Platform
from search_detect_land import comms
from search_detect_land import config
from search_detect_land import flight_log
from search_detect_land import flight_video

from pymavlink import mavutil


TAG_LOST_GRACE_S = 1.0      # missing this long = "lost"
NO_TAG_NOTE_S = 5.0         # "still looking" log interval
STATUS_PERIOD_S = 15.0      # periodic status line
META_PERIOD_S = 1.0         # camera metadata sample interval (costs a frame wait)
CLIP_LEVEL = 250            # pixel >= this counts as clipped (the ISP tops out ~252)
TAG_CELLS = 8               # tag36h11: 6x6 payload + 1-cell border each side
SMEAR_CELL_FRACTION = 1.0 / 3.0   # smear past this fraction of a cell = blurred
GCS_MIN_INTERVAL_S = 2.0    # rate limit for STATUSTEXT

# Overlay colours (BGR). Tags filtered out by TARGET_TAG_ID are grey.
COLOR_TAG = (0, 255, 0)
COLOR_OTHER = (150, 150, 150)
COLOR_CENTRE = (0, 0, 255)


def parse_args(argv=None):
    p = argparse.ArgumentParser(
        description="Passive AprilTag watcher: reports detections and records "
                    "the annotated camera view. Sends NO flight commands, so "
                    "it is safe to run while hand-flying in STABILIZE.")
    L.view_args(p)
    p.add_argument("--no-mavlink", action="store_true",
                   help="do not talk to the flight controller at all (bench "
                        "runs, or when the FC is not powered)")
    p.add_argument("--no-gcs-text", action="store_true",
                   help="do not send detections to the GCS as STATUSTEXT")
    p.add_argument("--fc-timeout", type=float, default=10.0,
                   help="seconds to wait for a heartbeat before giving up and "
                        "running camera-only (default 10)")
    p.add_argument("--tag-size", type=float, default=None,
                   help=f"black-square edge in METRES; wrong values silently "
                        f"scale z (default {L.TAG_SIZE})")
    p.add_argument("--tag-id", type=int, default=None,
                   help="only treat this tag id as the target (default: any). "
                        "Other ids are still detected, logged and drawn grey.")
    p.add_argument("--quad-decimate", type=float, default=None,
                   help=f"detector downsample before quad detection; higher is "
                        f"faster but kills detection range (default "
                        f"{L.QUAD_DECIMATE})")
    p.add_argument("--quad-sigma", type=float, default=None,
                   help=f"detector blur; a little HELPS small/distant tags on a "
                        f"noisy image (default {L.QUAD_SIGMA})")
    p.add_argument("--max-exposure-us", type=int, default=None,
                   help=f"cap the shutter to fight motion blur, AE still on; "
                        f"0 disables (default {L.MAX_EXPOSURE_US}). The overlay "
                        f"shows the exposure actually used -- check it moved.")
    p.add_argument("--manual-exposure-us", type=int, default=None,
                   help="pin the shutter with AE OFF -- always takes effect, "
                        "but does not adapt to light (use --gain with it)")
    p.add_argument("--gain", type=float, default=None,
                   help=f"analogue gain for --manual-exposure-us (default "
                        f"{L.MANUAL_GAIN}); raise it if the image goes dark")
    p.add_argument("--ev", type=float, default=None, metavar="STOPS",
                   help=f"auto-exposure compensation in stops; NEGATIVE keeps "
                        f"the white tag from clipping (default "
                        f"{L.EXPOSURE_VALUE}). Sweep this while watching the "
                        f"clip%% column -- you want the tag's BLACK back, not a "
                        f"pretty picture.")
    p.add_argument("--ae-constraint", type=int, default=None, choices=(0, 1, 2, 3),
                   help=f"AE objective: 0=Normal 1=Highlight 2=Shadows 3=Custom "
                        f"(default {L.AE_CONSTRAINT_MODE}). Highlight protects "
                        f"the brightest thing in frame, which IS the tag.")
    p.add_argument("--fixed-focus", type=float, nargs="?", const=0.0,
                   default=None, metavar="DIOPTRES",
                   help="disable continuous autofocus and pin the lens "
                        "(0 = infinity, 1.0 = 1 m, 2.0 = 0.5 m). Try this if "
                        "capping exposure did not sharpen fast motion -- AF "
                        "hunting looks just like blur.")
    config.config_args(p)
    return p.parse_args(argv)


def apply_overrides(args, log):
    """Apply the CLI overrides to LandOnAprilTag's settings for this run.

    Runs after flight.toml, so flags win. Nothing on disk changes.
    """
    if args.tag_size is not None:
        L.TAG_SIZE = args.tag_size
    if args.tag_id is not None:
        L.TARGET_TAG_ID = args.tag_id
    if args.quad_decimate is not None:
        L.QUAD_DECIMATE = args.quad_decimate
    if args.quad_sigma is not None:
        L.QUAD_SIGMA = args.quad_sigma
    if args.max_exposure_us is not None:
        L.MAX_EXPOSURE_US = args.max_exposure_us
    if args.manual_exposure_us is not None:
        L.MANUAL_EXPOSURE_US = args.manual_exposure_us
    if args.gain is not None:
        L.MANUAL_GAIN = args.gain
    if args.ev is not None:
        L.EXPOSURE_VALUE = args.ev
    if args.ae_constraint is not None:
        L.AE_CONSTRAINT_MODE = args.ae_constraint
    if args.fixed_focus is not None:
        L.AF_MODE = 0
        L.LENS_POSITION = args.fixed_focus
    config.refresh_derived(L)     # keep SEND_PERIOD in step with SEND_HZ
    log.config(TAG_SIZE=L.TAG_SIZE, TARGET_TAG_ID=L.TARGET_TAG_ID,
               CAM_RES=L.CAM_RES, SENSOR_MODE=L.SENSOR_MODE,
               QUAD_DECIMATE=L.QUAD_DECIMATE, QUAD_SIGMA=L.QUAD_SIGMA,
               NTHREADS=L.NTHREADS, MAX_EXPOSURE_US=L.MAX_EXPOSURE_US,
               MANUAL_EXPOSURE_US=L.MANUAL_EXPOSURE_US,
               MANUAL_GAIN=L.MANUAL_GAIN, AF_MODE=L.AF_MODE,
               LENS_POSITION=L.LENS_POSITION,
               AE_CONSTRAINT_MODE=L.AE_CONSTRAINT_MODE,
               EXPOSURE_VALUE=L.EXPOSURE_VALUE)


def connect_fc(args, log):
    """Connect to the FC for telemetry only. Returns the link, or None.

    Without an FC the run carries on camera-only.
    """
    if args.no_mavlink:
        log.event("--no-mavlink: camera only, not connecting to the FC.")
        return None
    try:
        mav = comms.connect(L, log, timeout=args.fc_timeout,
                                  purpose="telemetry only")
    except Exception as exc:
        log.event("!! Cannot open %s (%s) -- carrying on camera-only.",
                  L.CONNECTION_STRING, exc)
        return None
    if mav is None:
        log.event("!! No heartbeat in %.0fs -- carrying on camera-only "
                  "(mode/altitude columns will be blank).", args.fc_timeout)
        return None
    log.event("Heartbeat: system %d, component %d",
              mav.target_system, mav.target_component)
    L.request_message_interval(mav, mavutil.mavlink.MAVLINK_MSG_ID_VFR_HUD, 4)
    # Tilt rate, for the motion-smear estimate.
    L.request_message_interval(mav, mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE, 10)
    return mav


def gcs_say(mav, args, state, text):
    """Send one rate-limited STATUSTEXT. Never raises."""
    if mav is None or args.no_gcs_text:
        return
    now = time.monotonic()
    if now - state["last_gcs"] < GCS_MIN_INTERVAL_S:
        return
    state["last_gcs"] = now
    try:
        mav.mav.statustext_send(mavutil.mavlink.MAV_SEVERITY_INFO,
                                text[:50].encode("utf-8"))
    except Exception:
        pass        # a telemetry hiccup must not interrupt the watch


def read_meta(picam2, log_once):
    """Exposure / gain / focus metadata from the camera, or {}."""
    if picam2 is None:              # sim camera
        return {}
    try:
        return picam2.capture_metadata() or {}
    except Exception as exc:
        log_once(exc)
        return {}


def draw_tag(frame, r, is_target, tz=None):
    """Outline the tag, mark its centre, label it."""
    color = COLOR_TAG if is_target else COLOR_OTHER
    corners = r.corners.astype(int)
    for i in range(4):
        cv2.line(frame, tuple(corners[i]), tuple(corners[(i + 1) % 4]),
                 color, 2, cv2.LINE_AA)
    # Corner dots stay visible when the tag is tiny.
    for c in corners:
        cv2.circle(frame, tuple(c), 3, color, -1)
    centre = tuple(r.center.astype(int))
    cv2.circle(frame, centre, 5, COLOR_CENTRE, -1)
    label = f"ID{r.tag_id}" if is_target else f"ID{r.tag_id} (not target)"
    if tz is not None:
        label += f" z={tz:.2f}m m={r.decision_margin:.0f}"
    cv2.putText(frame, label, (centre[0] + 10, centre[1] - 10),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(frame, label, (centre[0] + 10, centre[1] - 10),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 1, cv2.LINE_AA)


def _median(xs):
    s = sorted(xs)
    n = len(s)
    return None if not n else (s[n // 2] if n % 2 else (s[n // 2 - 1] + s[n // 2]) / 2)


def diagnose_exposure(log, diag, picam2):
    """Log which camera fault (cap, blur, clipping) this run showed. Reports only."""
    exps = [e for e in diag["exposure"] if e]
    gains = [g for g in diag["gain"] if g]
    clips = diag["clip"]
    smears = [s for s in diag["smear"] if s is not None]
    if not exps and not clips:
        return
    log.event("-" * 62)
    log.event("EXPOSURE / BLUR")

    exp_med = _median(exps)
    gain_med = _median(gains)
    if exp_med:
        log.event("  exposure: median %.2f ms   gain: median %.2f",
                  exp_med / 1000.0, gain_med or float("nan"))

    # 1. Is the shutter cap enforceable in this mode? (A short exposure alone
    # doesn't prove it; bright light gives that anyway.)
    if exp_med and L.MANUAL_EXPOSURE_US <= 0 and L.MAX_EXPOSURE_US > 0:
        try:
            mode_min = picam2.camera_controls["FrameDurationLimits"][0]
        except Exception:
            mode_min = None
        enforceable = mode_min is None or L.MAX_EXPOSURE_US >= mode_min
        if not enforceable:
            log.event("  MAX_EXPOSURE_US=%d us is below this mode's %d us floor, "
                      "so it is INOPERATIVE -- whatever the exposure came out "
                      "at, the cap did not cause it.",
                      L.MAX_EXPOSURE_US, mode_min)
            if exp_med > L.MAX_EXPOSURE_US * 1.5:
                log.event("  !! and AE ran to %.0f us. Pin it if that is too "
                          "long for the motion: --manual-exposure-us %d",
                          exp_med, L.MAX_EXPOSURE_US)
            else:
                log.event("     AE chose %.0f us on its own here -- the light "
                          "is doing the work, not the setting. In dimmer light "
                          "nothing stops it running back out to %d us.",
                          exp_med, mode_min)
        elif exp_med > L.MAX_EXPOSURE_US * 1.5:
            log.event("  !! MAX_EXPOSURE_US=%d us but the camera ran %.0f us.",
                      L.MAX_EXPOSURE_US, exp_med)
        else:
            log.event("  shutter cap is enforceable and holding (asked %d us, "
                      "got %.0f us).", L.MAX_EXPOSURE_US, exp_med)

    # 1b. Is the shutter short enough in this light?
    if exp_med:
        if exp_med <= L.BLUR_CEILING_US:
            log.event("  shutter is %.2f ms, under the %.1f ms blur ceiling -- "
                      "motion blur is NOT limiting this run.",
                      exp_med / 1000.0, L.BLUR_CEILING_US / 1000.0)
        else:
            log.event("  !! shutter is %.2f ms, over the %.1f ms blur ceiling. "
                      "Expect smeared decodes whenever the quad moves. In "
                      "daylight AE should be far below this -- if it is not, "
                      "the light is poor, not the settings.",
                      exp_med / 1000.0, L.BLUR_CEILING_US / 1000.0)

    # 2. Clipping.
    clip_med = _median(clips)
    if clip_med is not None:
        worst = max(clips)
        log.event("  clipped pixels: median %.2f%%  worst %.2f%%", clip_med, worst)
        if clip_med > 1.0:
            log.event("  !! The frame is clipping. A white paper tag saturates "
                      "long before the scene average does, and a saturated tag "
                      "has no black border left to find. Lower it: --ev %.1f",
                      min(L.EXPOSURE_VALUE - 1.0, -1.0))

    # 3. Motion smear relative to the tag's cell size.
    if smears:
        log.event("  motion smear: median %.2f px  p90 %.2f px  worst %.2f px",
                  _median(smears), sorted(smears)[int(len(smears) * 0.9)],
                  max(smears))
        if diag["blurred"]:
            log.event("  !! %d of %d frames with a tag exceeded 1/3 of a cell "
                      "-- that is motion blur, not a detector problem.",
                      diag["blurred"], diag["with_tag_and_smear"])
            if exp_med:
                log.event("     Halving the exposure halves the smear; so does "
                          "halving the tilt rate, and that one costs no light.")
    elif not diag["tilt_seen"]:
        log.event("  motion smear: not measured (no FC telemetry this run).")

    # 4. Gain headroom: how short a shutter this light allows.
    if exp_med and gain_med:
        try:
            gmax = picam2.camera_controls["AnalogueGain"][1]
        except Exception:
            gmax = None
        if gmax:
            afford = exp_med * (gain_med / gmax)
            log.event("  gain headroom: at %.2f now and %.1f max, the shortest "
                      "exposure this light supports is about %.2f ms.",
                      gain_med, gmax, afford / 1000.0)
            log.event("     Only true for THE LIGHT THIS RUN SAW. Daylight is "
                      "~7-10 stops brighter than a room, so an indoor number "
                      "understates what you can afford outdoors -- it can tell "
                      "you to go outside, never that a shutter speed is safe.")
            if afford > 4000:
                log.event("     That is not enough for a moving quad -- you are "
                          "light-limited, so fly it in brighter light rather "
                          "than chasing camera settings.")


def summarise(log, stats, frames, frames_with_tag, elapsed, video):
    """Log detection rate and the range each tag decoded at."""
    log.event("=" * 62)
    log.event("SUMMARY")
    rate = (frames / elapsed) if elapsed > 0 else 0.0
    log.event("  frames: %d in %.1fs (%.1f fps)", frames, elapsed, rate)
    if frames:
        log.event("  frames with a tag: %d (%.1f%%)", frames_with_tag,
                  100.0 * frames_with_tag / frames)
    if not stats:
        log.event("  NO TAG WAS EVER DETECTED.")
        log.event("  Check, in this order: is the tag in frame at all (watch "
                  "the recording)? is it in focus / not motion-blurred? is it "
                  "tag36h11? is it big enough in the image?")
    for tid in sorted(stats):
        s = stats[tid]
        log.event("  ID%-4d %6d frames  decoded out to %.2f m (closest %.2f m)"
                  "  best margin %.0f  %s",
                  tid, s["count"], s["z_max"], s["z_min"], s["margin_max"],
                  "TARGET" if s["target"] else "(not the target id)")
    if video is not None and video.path is not None:
        log.event("  video: %s   <-- scp this off the Pi", video.path.name)
    log.event("=" * 62)


def main(args=None):
    args = args if args is not None else parse_args()
    log = flight_log.open_log("WatchAprilTag")
    log.event("PASSIVE WATCH -- no flight commands are sent. Safe to run while "
              "hand-flying in STABILIZE.")
    # flight.toml first, then the CLI flags on top.
    try:
        config.load_from_args(args, log, L)
    except config.ConfigError as exc:
        log.event("!! Bad config:\n%s", exc)
        log.close()
        return
    apply_overrides(args, log)

    show_window, video = L.open_view(args, log)
    draw = show_window or (video is not None)

    mav = connect_fc(args, log)
    gate = L.GroundGate(log) if mav is not None else None
    if gate is not None:
        gate.request(mav)

    camera = Platform.open_camera(L, log).start()
    camera_params = camera.camera_params
    fx_px = camera_params[0]      # focal length in px; sets the smear scale
    picam2 = camera.picam2        # for metadata only; None in the sim
    detector = L.build_detector()
    log.event("Watching for tag36h11 (%s). Ctrl-C to stop and write the "
              "summary.",
              "any id" if L.TARGET_TAG_ID is None else f"id {L.TARGET_TAG_ID}")

    # Per-id detection stats, for the summary.
    stats = {}
    state = {"last_gcs": 0.0}
    frames = 0
    frames_with_tag = 0
    last_any_seen = 0.0         # last frame with ANY detection
    last_no_tag_note = 0.0
    last_status = time.monotonic()
    last_meta = 0.0
    meta = {}
    alt_m = None
    tilt_dps = None       # body tilt rate from the FC; None = no telemetry
    # Samples for the end-of-run exposure diagnosis.
    diag = {"exposure": [], "gain": [], "clip": [], "smear": [],
            "blurred": 0, "with_tag_and_smear": 0, "tilt_seen": False}
    mode = "n/a"
    loop_hz = 0.0
    last_loop = None
    meta_warned = []

    def meta_warn(exc):
        if not meta_warned:
            meta_warned.append(True)
            log.event("!! Camera metadata unavailable (%s) -- exposure/focus "
                      "columns will be blank.", exc)

    t_start = time.monotonic()
    try:
        while True:
            # Drain telemetry without blocking.
            if mav is not None:
                while True:
                    msg = mav.recv_match(blocking=False)
                    if msg is None:
                        break
                    gate.observe(msg)
                    if msg.get_type() == 'VFR_HUD':
                        alt_m = msg.alt
                    elif msg.get_type() == 'ATTITUDE':
                        # Roll/pitch rate is what smears the image.
                        tilt_dps = math.degrees(
                            math.hypot(msg.rollspeed, msg.pitchspeed))
                mode = mav.flightmode

            shot = camera.read(want_color=draw)
            frame, gray = shot.color, shot.gray

            # Percent of the frame clipped to white (subsampled for speed).
            clip_pct = float((gray[::4, ::4] >= CLIP_LEVEL).mean()) * 100.0

            # Motion blur in pixels: fx * tilt_rate * exposure.
            smear_px = None
            exp_us = meta.get("ExposureTime")
            if tilt_dps is not None and exp_us:
                smear_px = fx_px * math.radians(tilt_dps) * (exp_us / 1e6)
            diag["clip"].append(clip_pct)
            if exp_us:
                diag["exposure"].append(exp_us)
            if meta.get("AnalogueGain"):
                diag["gain"].append(meta["AnalogueGain"])
            if smear_px is not None:
                diag["smear"].append(smear_px)
            if tilt_dps is not None:
                diag["tilt_seen"] = True

            t_detect = time.monotonic()
            results = detector.detect(gray, estimate_tag_pose=True,
                                      camera_params=camera_params,
                                      tag_size=L.TAG_SIZE)
            detect_ms = (time.monotonic() - t_detect) * 1000.0

            now = time.monotonic()
            if last_loop is not None and now > last_loop:
                inst_hz = 1.0 / (now - last_loop)
                loop_hz = inst_hz if not loop_hz else 0.8 * loop_hz + 0.2 * inst_hz
            last_loop = now
            frames += 1

            if now - last_meta >= META_PERIOD_S:
                last_meta = now
                meta = read_meta(picam2, meta_warn)

            target = None       # the one matching TARGET_TAG_ID (or the first)
            seen_now = set()
            for r in results:
                is_target = (L.TARGET_TAG_ID is None or
                             r.tag_id == L.TARGET_TAG_ID)
                tz = float(r.pose_t.flatten()[2])
                seen_now.add(r.tag_id)

                s = stats.get(r.tag_id)
                if s is None:
                    s = stats[r.tag_id] = {"count": 0, "visible": False,
                                           "last": 0.0, "target": is_target,
                                           "z_min": tz, "z_max": tz,
                                           "margin_max": 0.0}
                s["count"] += 1
                s["last"] = now
                s["z_min"] = min(s["z_min"], tz)
                s["z_max"] = max(s["z_max"], tz)
                s["margin_max"] = max(s["margin_max"], float(r.decision_margin))

                # Log once when a tag appears, not every frame.
                if not s["visible"]:
                    s["visible"] = True
                    tx, ty, _ = r.pose_t.flatten()
                    log.event(">>> TAG ID%d DETECTED  x=%+.2f y=%+.2f z=%.2fm  "
                              "margin=%.0f hamming=%d  alt=%s mode=%s%s",
                              r.tag_id, tx, ty, tz, r.decision_margin,
                              r.hamming,
                              "?" if alt_m is None else f"{alt_m:.1f}m", mode,
                              "" if is_target else "  [NOT the target id]")
                    gcs_say(mav, args, state,
                            f"AprilTag ID{r.tag_id} SEEN z={tz:.1f}m")

                if is_target and target is None:
                    target = r
                    if smear_px is not None:
                        diag["with_tag_and_smear"] += 1
                        cell = fx_px * L.TAG_SIZE / (TAG_CELLS * max(tz, 0.01))
                        if smear_px > cell * SMEAR_CELL_FRACTION:
                            diag["blurred"] += 1
                if draw:
                    draw_tag(frame, r, is_target, tz)

            if seen_now:
                last_any_seen = now
                frames_with_tag += 1

            for tid, s in stats.items():
                if s["visible"] and tid not in seen_now and \
                        (now - s["last"]) >= TAG_LOST_GRACE_S:
                    s["visible"] = False
                    log.event(">>> TAG ID%d LOST (%.1fs without a detection)  "
                              "alt=%s mode=%s", tid, now - s["last"],
                              "?" if alt_m is None else f"{alt_m:.1f}m", mode)
                    gcs_say(mav, args, state, f"AprilTag ID{tid} LOST")

            if not seen_now and (now - last_no_tag_note) >= NO_TAG_NOTE_S:
                last_no_tag_note = now
                if last_any_seen:
                    log.event("... no tag in view (%.1fs since the last one)",
                              now - last_any_seen)
                else:
                    log.event("... no tag in view yet (nothing detected since "
                              "start)")

            if now - last_status >= STATUS_PERIOD_S:
                last_status = now
                log.event("[watch] t=%.0fs  %.1f fps  detect %.0f ms  "
                          "%d/%d frames with a tag  mode=%s alt=%s",
                          now - t_start, loop_hz, detect_ms, frames_with_tag,
                          frames, mode,
                          "?" if alt_m is None else f"{alt_m:.1f}")

            row = dict(mode=mode, active=0,
                       phase="TAG" if seen_now else "SEARCH",
                       tag=int(bool(seen_now)), n_tags=len(results),
                       detect_ms=round(detect_ms, 1),
                       loop_hz=round(loop_hz, 2),
                       exposure_us=meta.get("ExposureTime"),
                       gain=meta.get("AnalogueGain"),
                       clip_pct=round(clip_pct, 2),
                       tilt_dps=None if tilt_dps is None else round(tilt_dps, 1),
                       smear_px=None if smear_px is None else round(smear_px, 2),
                       focus_fom=meta.get("FocusFoM"))
            if alt_m is not None:
                row["alt_m"] = round(alt_m, 2)
            if gate is not None:
                row["landed"] = gate.name
                row["fc_armed"] = int(gate.motors_armed)
            if target is not None:
                tx, ty, tz = target.pose_t.flatten()
                _, _, tag_yaw = L.rotation_matrix_to_euler_angles(target.pose_R)
                row.update(tag_id=target.tag_id, x=round(tx, 4),
                           y=round(ty, 4), z=round(tz, 4),
                           yaw_err_deg=round(tag_yaw, 2),
                           decision_margin=round(float(target.decision_margin), 1))
            log.row(**row)

            if draw:
                if target is not None:
                    tx, ty, tz = target.pose_t.flatten()
                    tag_line = (f"ID{target.tag_id}  x={tx:+.2f} y={ty:+.2f} "
                                f"z={tz:.2f}m  margin={target.decision_margin:.0f}")
                elif seen_now:
                    tag_line = f"tags {sorted(seen_now)} -- none is the target id"
                else:
                    tag_line = ("NO TAG" if not last_any_seen else
                                f"NO TAG for {now - last_any_seen:.1f}s")
                exp = meta.get("ExposureTime")
                fom = meta.get("FocusFoM")
                gain = meta.get("AnalogueGain")
                # Show smear relative to the tag's cell size.
                if smear_px is None:
                    smear_line = ("smear: n/a (no FC telemetry)" if tilt_dps is None
                                  else "smear: n/a (no exposure metadata)")
                else:
                    smear_line = (f"tilt={tilt_dps:5.1f}deg/s  "
                                  f"smear={smear_px:5.2f}px")
                    if target is not None:
                        tz = float(target.pose_t.flatten()[2])
                        cell = fx_px * L.TAG_SIZE / (TAG_CELLS * max(tz, 0.01))
                        smear_line += (f"  cell={cell:5.2f}px  "
                                       f"{'OK' if smear_px <= cell * SMEAR_CELL_FRACTION else 'BLURRED'}")
                flight_video.draw_status(frame, [
                    f"WatchAprilTag  t={log.elapsed():6.1f}s  PASSIVE",
                    f"mode={mode}  alt={'?' if alt_m is None else f'{alt_m:.1f}m'}"
                    f"  {loop_hz:.1f}fps  detect {detect_ms:.0f}ms",
                    tag_line,
                    f"seen {frames_with_tag}/{frames} frames"
                    f"{'' if exp is None else f'   exp={exp}us'}"
                    f"{'' if gain is None else f' gain={gain:.1f}'}"
                    f"   clip={clip_pct:.1f}%"
                    f"{'' if fom is None else f' focus={fom}'}",
                    smear_line,
                ])
                flight_video.draw_crosshair(frame)
                cv2.putText(frame, "PASSIVE WATCH: NO COMMANDS SENT",
                            (10, frame.shape[0] - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 165, 255), 2)
                if video is not None:
                    video.write(frame)
                if show_window:
                    cv2.imshow("WatchAprilTag (passive)", frame)
                    if cv2.waitKey(1) & 0xFF == ord('q'):
                        break

    except KeyboardInterrupt:
        log.event(">>> Ctrl-C -- stopping.")
    except Exception:
        log.exception("in main loop")
        raise
    finally:
        summarise(log, stats, frames, frames_with_tag,
                  time.monotonic() - t_start, video)
        try:
            # Before stop(), while the camera can still report its limits.
            diagnose_exposure(log, diag, picam2)
        except Exception as exc:
            log.event("(exposure diagnosis skipped: %s)", exc)
        camera.stop()
        if video is not None:
            video.close()       # release the encoder or the file is unplayable
        if show_window:
            cv2.destroyAllWindows()
        if mav is not None:
            try:
                mav.close()
            except Exception:
                pass
        log.event("Logs: %s | %s", log.log_path.name, log.csv_path.name)
        log.close()


if __name__ == "__main__":
    main()
