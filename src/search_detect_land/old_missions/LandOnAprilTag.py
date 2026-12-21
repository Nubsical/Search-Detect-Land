"""Centre over an AprilTag, descend onto it, and hand off to LAND.

While the FC is in GUIDED_NOGPS (ch6 switch up), this script:

  1. detects the downward-facing tag,
  2. tilts to centre the quad over it (PD controller) and yaws to face the
     tag's front, holding altitude,
  3. descends while centred and aligned, and hands touchdown to the FC's LAND
     mode once the tag is lost while low and centred (it overflows the frame)
     or a safety-floor altitude is reached.

If the tag is lost while high it hovers level and never descends blind.
Flip ch6 down at any time to take back manual control. It will not act until
it has seen a mode other than GUIDED_NOGPS since starting.

Bench-test props off first: the sign conventions depend on the camera mount.
Design notes and measurements: docs/old_missions.md.
"""

import argparse
import math
import os
import sys
import time

import cv2
import numpy as np
from pupil_apriltags import Detector
from pymavlink import mavutil

from search_detect_land import comms
from search_detect_land import config
from search_detect_land import flight_log
from search_detect_land import flight_video
from search_detect_land import Platform
# Re-exported for CenterOnAprilTag / BenchTiltProbe, which use them as `L.`.
from search_detect_land.comms import (GroundGate, check_tx_path, read_param,
                         request_message_interval)

# Imported by name so they are attributes of this module, where config.py
# and Platform.apply override them.
from search_detect_land.settings import (  # noqa: E402
    PLATFORM, CAMERA, CONNECTION_STRING, BAUD_RATE, TARGET_MODE, LAND_MODE,
    TAG_SIZE, TARGET_TAG_ID, SENSOR_MODE, CAM_RES, MAX_EXPOSURE_US,
    MANUAL_EXPOSURE_US, MANUAL_GAIN, BLUR_CEILING_US, AE_CONSTRAINT_MODE,
    EXPOSURE_VALUE, AF_MODE, LENS_POSITION, SHOW_WINDOW, RECORD_VIDEO,
    VIDEO_WIDTH, VIDEO_FPS,
)

# Detector.
QUAD_DECIMATE = 1.0         # >1 is faster but shortens detection range
QUAD_SIGMA = 0.5            # blur before detection; helps distant tags
NTHREADS = 4

# Command rate. Must stay well inside GUID_TIMEOUT (3 s).
SEND_HZ = 10
SEND_PERIOD = 1.0 / SEND_HZ     # recomputed by config.refresh_derived()

# SET_ATTITUDE_TARGET type_mask. Must be 0: ArduPilot discards any message
# whose body-rate ignore bits are only partly set.
TYPE_MASK = 0

# Thrust is a climb-rate command in GUIDED_NOGPS: 0.5 = hold altitude.
HOVER_THRUST = 0.50         # while lining up, or when the tag is lost
DESCEND_THRUST = 0.42       # once centred and aligned

# Horizontal PD controller: tag offset (m, camera frame) -> tilt (deg).
# Gains are limited by ~309 ms of loop delay; see docs/old_missions.md.
KP_TILT = 4.0               # deg per metre of offset
KD_TILT = 4.0               # deg per m/s of offset change
MAX_TILT_DEG = 8.0

# Sign conventions, measured on the bench 2026-08-08 by sliding the airframe
# over a tag (see docs/old_missions.md).
INVERT_ROLL = True
INVERT_PITCH = True
SWAP_XY = False             # camera axes are aligned with the airframe

# Correct the tag offset for the quad's own tilt (see derotate()).
DEROTATE = True
DEROTATE_MAX_TILT_DEG = 40.0    # skip the correction past this tilt

# Where the tag sits in the camera frame when the quad centre is over it.
# Measure by holding the quad level and centred and reading BenchDryRun's x/y.
SETPOINT_X_M = 0.0
SETPOINT_Y_M = 0.0

# Yaw: turn so the quad's front faces the tag's front.
KP_YAW = 1.2                # rad/s per rad of yaw error
MAX_YAW_RATE_DEGS = 25.0    # faster yaw sweeps the tag across the frame
INVERT_YAW = False

# Gates.
CENTRE_TOL_M = 0.08         # |x| and |y| under this = centred
YAW_TOL_DEG = 8.0           # yaw error under this = aligned

# Hand-off to LAND.
COMMIT_ALT_M = 0.50         # tag lost at or below this z while centred ->
COMMIT_LOST_S = 0.4         # ...for this long -> hand off to LAND
MIN_TRACK_ALT_M = 0.20      # still visible but this low and centred -> LAND

# This mission's keys that flight.toml may override, on top of settings.py's
# (config.SCHEMA). name -> (type, min, max); the bounds are typo guards.
# Deliberately code-only: TYPE_MASK, SEND_HZ, HOVER_THRUST, DESCEND_THRUST,
# the COMMIT_*/MIN_TRACK_* landing gates.
CONFIG_SCHEMA = {
    "aircraft": {
        # Sign conventions (found with BenchTiltProbe / BenchDryRun).
        "invert_roll":        (bool,  None, None),
        "invert_pitch":       (bool,  None, None),
        "swap_xy":            (bool,  None, None),
        "invert_yaw":         (bool,  None, None),
        # Camera mounting lever arm (metres, camera frame).
        "setpoint_x_m":       (float, -1.0, 1.0),
        "setpoint_y_m":       (float, -1.0, 1.0),
    },
    "tuning": {
        # Horizontal PD controller.
        "kp_tilt":            (float, 0.0,  20.0),
        "kd_tilt":            (float, 0.0,  20.0),
        "max_tilt_deg":       (float, 0.5,  25.0),
        # Yaw alignment.
        "kp_yaw":             (float, 0.0,  5.0),
        "max_yaw_rate_degs":  (float, 1.0,  90.0),
        # Gates.
        "centre_tol_m":       (float, 0.01, 1.0),
        "yaw_tol_deg":        (float, 1.0,  45.0),
        # Attitude de-rotation.
        "derotate":           (bool,  None, None),
        "derotate_max_tilt_deg": (float, 5.0, 80.0),
        # Detector.
        "quad_decimate":      (float, 1.0,  4.0),
        "quad_sigma":         (float, 0.0,  2.0),
        "nthreads":           (int,   1,    8),
    },
}


def rotation_matrix_to_euler_angles(R):
    """Return (roll, pitch, yaw) in DEGREES from a 3x3 rotation matrix."""
    sy = math.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2)
    singular = sy < 1e-6
    if not singular:
        roll = math.atan2(R[2, 1], R[2, 2])
        pitch = math.atan2(-R[2, 0], sy)
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:
        roll = math.atan2(-R[1, 2], R[1, 1])
        pitch = math.atan2(-R[2, 0], sy)
        yaw = 0.0
    return np.degrees([roll, pitch, yaw])


def euler_to_quaternion(roll_deg, pitch_deg, yaw_deg):
    """(roll, pitch, yaw) in DEGREES -> quaternion (w, x, y, z)."""
    r = math.radians(roll_deg) * 0.5
    p = math.radians(pitch_deg) * 0.5
    y = math.radians(yaw_deg) * 0.5
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y_ = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return [w, x, y_, z]


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def build_detector():
    """The tag36h11 detector (shared with the bench tools)."""
    return Detector(families="tag36h11", nthreads=NTHREADS,
                    quad_decimate=QUAD_DECIMATE, quad_sigma=QUAD_SIGMA,
                    refine_edges=1, decode_sharpening=0.25)


def display_available(log=None):
    """True if a cv2 preview window can be opened (cv2.imshow raises over SSH)."""
    if not SHOW_WINDOW:
        return False
    if os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"):
        return True
    if log is not None:
        log.event("No DISPLAY (SSH session?) -- preview window disabled. "
                  "The annotated view goes to the recording instead.")
    return False


def view_args(parser):
    """Add --no-window / --no-video / --video-width / --video-fps."""
    parser.add_argument("--no-window", action="store_true",
                        help="never open the cv2 preview window (default over "
                             "SSH, where there is no display anyway)")
    parser.add_argument("--no-video", action="store_true",
                        help="do not record the annotated view to logs/*.mp4")
    parser.add_argument("--video-width", type=int, default=VIDEO_WIDTH,
                        help=f"downscale recorded frames to this width "
                             f"(default {VIDEO_WIDTH})")
    parser.add_argument("--video-fps", type=float, default=VIDEO_FPS,
                        help=f"recording frame rate (default {VIDEO_FPS})")
    return parser


def open_view(args, log):
    """Return (show_window, recorder or None) from the flags and settings."""
    show = (not args.no_window) and display_available(log)
    record = RECORD_VIDEO and not args.no_video
    video = (flight_video.open_video(log, fps=args.video_fps,
                                    width=args.video_width)
             if record else None)
    if not show and video is None:
        log.event("No preview window and no recording -- running blind "
                  "(logs only).")
    return show, video


def set_mode(mav, mode_name, log=None):
    """Request a flight-mode change on the FC (best effort)."""
    mode_id = mav.mode_mapping().get(mode_name)
    if mode_id is None:
        msg = f"!! FC has no mode '{mode_name}' -- cannot hand off"
        (log.event if log is not None else print)(msg)
        return
    mav.mav.set_mode_send(
        mav.target_system,
        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        mode_id,
    )


def send_attitude(mav, roll_deg, pitch_deg, target_yaw_deg, yaw_rate_rads, thrust):
    """Send SET_ATTITUDE_TARGET: roll/pitch, heading, yaw rate, thrust.

    target_yaw_deg is an absolute earth-frame heading (0 = north), not a
    correction. Roll and pitch rates are sent as 0 (they can't be masked off).
    """
    quat = euler_to_quaternion(roll_deg, pitch_deg, target_yaw_deg)
    mav.mav.set_attitude_target_send(
        0,                       # time_boot_ms (0 is fine)
        mav.target_system,
        mav.target_component,
        TYPE_MASK,
        quat,
        0.0,                     # body_roll_rate  -> hold commanded roll
        0.0,                     # body_pitch_rate -> hold commanded pitch
        yaw_rate_rads,           # body_yaw_rate   -> yaw alignment (feed-forward)
        thrust,                  # thrust -> climb rate (0.5 = hold alt)
    )


def derotate(ox, oy, oz, roll_deg, pitch_deg):
    """Remove the apparent tag offset caused by the quad's own tilt.

    The camera tilts with the airframe, so a tilted quad sees the tag shifted
    by z*tan(tilt). The sign follows INVERT_ROLL/INVERT_PITCH (both describe
    the camera mount). ox/oy are after SWAP_XY. Returns the corrected (ox, oy);
    with roll/pitch None, returns them unchanged.
    """
    if roll_deg is None or pitch_deg is None or not DEROTATE:
        return ox, oy
    if abs(roll_deg) >= DEROTATE_MAX_TILT_DEG or abs(pitch_deg) >= DEROTATE_MAX_TILT_DEG:
        return ox, oy
    sign_r = 1.0 if INVERT_ROLL else -1.0
    sign_p = 1.0 if INVERT_PITCH else -1.0
    ox = ox + sign_r * oz * math.tan(math.radians(roll_deg))
    oy = oy + sign_p * oz * math.tan(math.radians(pitch_deg))
    return ox, oy


def compute_command(offset_x, offset_y, offset_z, tag_yaw_deg, prev, dt,
                    roll_deg=None, pitch_deg=None):
    """Tag pose -> (roll_deg, pitch_deg, yaw_rate_rads, centred, aligned).

    prev holds the previous offsets for the D term and is updated in place.
    roll_deg/pitch_deg are the measured attitude, used to de-rotate the
    offset; pass None to skip that.
    """
    # Park the quad centre, not the camera, over the tag.
    offset_x -= SETPOINT_X_M
    offset_y -= SETPOINT_Y_M

    ox, oy = (offset_y, offset_x) if SWAP_XY else (offset_x, offset_y)

    ox, oy = derotate(ox, oy, offset_z, roll_deg, pitch_deg)

    if dt > 1e-3 and prev["t"] is not None:
        dx = (ox - prev["x"]) / dt
        dy = (oy - prev["y"]) / dt
    else:
        dx = dy = 0.0
    prev["x"], prev["y"], prev["t"] = ox, oy, time.time()

    roll_cmd = KP_TILT * ox + KD_TILT * dx
    pitch_cmd = KP_TILT * oy + KD_TILT * dy
    if INVERT_ROLL:
        roll_cmd = -roll_cmd
    if INVERT_PITCH:
        pitch_cmd = -pitch_cmd
    roll_cmd = clamp(roll_cmd, -MAX_TILT_DEG, MAX_TILT_DEG)
    pitch_cmd = clamp(pitch_cmd, -MAX_TILT_DEG, MAX_TILT_DEG)

    yaw_err_deg = tag_yaw_deg
    yaw_rate = math.radians(KP_YAW * yaw_err_deg)
    if INVERT_YAW:
        yaw_rate = -yaw_rate
    max_yaw = math.radians(MAX_YAW_RATE_DEGS)
    yaw_rate = clamp(yaw_rate, -max_yaw, max_yaw)

    centred = (abs(ox) < CENTRE_TOL_M and abs(oy) < CENTRE_TOL_M)
    aligned = (abs(yaw_err_deg) < YAW_TOL_DEG)
    return roll_cmd, pitch_cmd, yaw_rate, centred, aligned


def parse_args(argv=None):
    p = argparse.ArgumentParser(
        description="Centre on an AprilTag, descend, and hand off to LAND.")
    return config.config_args(view_args(p)).parse_args(argv)


def main(args=None):
    args = args if args is not None else parse_args()
    log = flight_log.open_log("LandOnAprilTag")

    # Apply flight.toml / --sim before anything reads the settings.
    try:
        config.load_from_args(args, log, sys.modules[__name__])
    except config.ConfigError as exc:
        log.event("!! Bad config -- refusing to fly on settings we cannot "
                  "parse:\n%s", exc)
        log.close()
        return

    show_window, video = open_view(args, log)
    draw = show_window or (video is not None)
    log.config(
        PLATFORM=PLATFORM, CAMERA=CAMERA, CONNECTION_STRING=CONNECTION_STRING,
        TYPE_MASK=TYPE_MASK, SEND_HZ=SEND_HZ,
        HOVER_THRUST=HOVER_THRUST, DESCEND_THRUST=DESCEND_THRUST,
        KP_TILT=KP_TILT, KD_TILT=KD_TILT, MAX_TILT_DEG=MAX_TILT_DEG,
        DEROTATE=DEROTATE,
        KP_YAW=KP_YAW, MAX_YAW_RATE_DEGS=MAX_YAW_RATE_DEGS,
        INVERT_ROLL=INVERT_ROLL, INVERT_PITCH=INVERT_PITCH,
        SWAP_XY=SWAP_XY, INVERT_YAW=INVERT_YAW,
        SETPOINT_X_M=SETPOINT_X_M, SETPOINT_Y_M=SETPOINT_Y_M,
        CENTRE_TOL_M=CENTRE_TOL_M, YAW_TOL_DEG=YAW_TOL_DEG,
        COMMIT_ALT_M=COMMIT_ALT_M, COMMIT_LOST_S=COMMIT_LOST_S,
        MIN_TRACK_ALT_M=MIN_TRACK_ALT_M,
        TAG_SIZE=TAG_SIZE, TARGET_TAG_ID=TARGET_TAG_ID,
        CAM_RES=CAM_RES, SENSOR_MODE=SENSOR_MODE,
        QUAD_DECIMATE=QUAD_DECIMATE, QUAD_SIGMA=QUAD_SIGMA,
        SHOW_WINDOW=show_window, RECORD_VIDEO=(video is not None),
    )

    mav = comms.connect(sys.modules[__name__], log)

    if not check_tx_path(mav, log, HOVER_THRUST):
        log.event("Refusing to continue -- fix the link first. Nothing this "
                  "script commands can reach the FC.")
        if video is not None:
            video.close()
        log.close()
        return

    log.event(f"FC reports flight mode: '{mav.flightmode}' "
              f"(control triggers on '{TARGET_MODE}')")
    log.event("Flip channel-6 UP -> GUIDED_NOGPS -> approach+land starts.  "
              "DOWN/MIDDLE -> STABILIZE -> hands back to you.")
    log.event("Waiting to see a non-GUIDED_NOGPS mode once before control can "
              "trigger...")

    # ATTITUDE gives the heading that every attitude target is built from.
    request_message_interval(mav, mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE, SEND_HZ)
    gate = GroundGate(log)
    gate.request(mav)

    camera = Platform.open_camera(sys.modules[__name__], log).start()
    camera_params = camera.camera_params
    detector = build_detector()

    active = False          # are we currently commanding the vehicle?
    armed = False           # seen a non-GUIDED_NOGPS mode since startup?
    warned_unarmed = False
    landing = False         # handed off to FC LAND mode
    last_send = 0.0
    last_seen = 0.0         # time we last had a valid tag
    last_tz = None          # z (altitude) at the last valid detection
    last_centred = False    # were we centred at the last valid detection?
    prev = {"x": 0.0, "y": 0.0, "t": None}

    heading_rads = None     # from ATTITUDE; nothing is sent until we have it
    warned_no_heading = False
    meas_roll = meas_pitch = meas_yawspeed = 0.0
    alt_m = float('nan')

    try:
        while True:
            # Drain MAVLink (keeps mav.flightmode current) without blocking.
            while True:
                msg = mav.recv_match(blocking=False)
                if msg is None:
                    break
                gate.observe(msg)
                mtype = msg.get_type()
                if mtype == 'ATTITUDE':
                    heading_rads = msg.yaw
                    meas_roll = msg.roll
                    meas_pitch = msg.pitch
                    meas_yawspeed = msg.yawspeed
                elif mtype == 'VFR_HUD':
                    alt_m = msg.alt

            gate.poll()
            in_target = (mav.flightmode == TARGET_MODE)

            if not in_target:
                if not armed:
                    armed = True
                    log.event(f">>> Saw '{mav.flightmode}' (switch down/"
                              f"middle) -- armed. A later {TARGET_MODE} will "
                              f"now trigger approach+land.")
                if active:
                    active = False
                    landing = False
                    prev["t"] = None
                    gate.reset()
                    log.event(f">>> Mode is {mav.flightmode} -- stopping "
                              f"(FC ignores our commands outside "
                              f"{TARGET_MODE})")
            else:
                if armed and not active:
                    active = True
                    log.event(f">>> Mode is {TARGET_MODE} and armed -- "
                              f"searching for tag, then centre / align / "
                              f"land.")
                    gate.on_active("approach")
                elif not armed and not warned_unarmed:
                    warned_unarmed = True
                    log.event(f">>> In {TARGET_MODE} but NOT armed (started "
                              f"with the switch already up). Flip to "
                              f"STABILIZE, then back, to trigger.")

            shot = camera.read(want_color=draw)
            frame, gray = shot.color, shot.gray
            results = detector.detect(gray, estimate_tag_pose=True,
                                      camera_params=camera_params, tag_size=TAG_SIZE)

            tag = None
            for r in results:
                if TARGET_TAG_ID is None or r.tag_id == TARGET_TAG_ID:
                    tag = r
                    break

            now = time.time()
            do_send = active and (now - last_send) >= SEND_PERIOD

            if do_send and heading_rads is None:
                do_send = False
                if not warned_no_heading:
                    warned_no_heading = True
                    log.event("!! No ATTITUDE from the FC yet -- holding off "
                              "on commands (cannot build a heading target). "
                              "Check the FC is streaming ATTITUDE.")

            if tag is not None:
                tx, ty, tz = tag.pose_t.flatten()
                _, _, tag_yaw = rotation_matrix_to_euler_angles(tag.pose_R)
                last_seen = now
                last_tz = tz

                if do_send and not landing:
                    dt = SEND_PERIOD if prev["t"] is None else (now - last_send)
                    roll_c, pitch_c, yaw_rate, centred, aligned = compute_command(
                        tx, ty, tz, tag_yaw, prev, dt,
                        roll_deg=math.degrees(meas_roll),
                        pitch_deg=math.degrees(meas_pitch))
                    last_centred = centred

                    ready_to_descend = centred and aligned
                    if centred and tz <= MIN_TRACK_ALT_M:
                        landing = True
                        log.event(f">>> At z={tz:.2f} m (<= "
                                  f"{MIN_TRACK_ALT_M} floor) and centred -- "
                                  f"handing off to {LAND_MODE} for touchdown.")
                        set_mode(mav, LAND_MODE, log)
                    else:
                        thrust = DESCEND_THRUST if ready_to_descend else HOVER_THRUST
                        # Heading target = measured heading + this cycle's turn.
                        target_yaw_deg = math.degrees(
                            heading_rads + yaw_rate * dt)
                        send_attitude(mav, roll_c, pitch_c, target_yaw_deg,
                                      yaw_rate, thrust)
                        phase = "DESCEND" if ready_to_descend else "ALIGN"
                        log.event(f"[{phase}] x={tx:+.2f} y={ty:+.2f} "
                                  f"z={tz:.2f}m yawErr={tag_yaw:+.1f} -> "
                                  f"roll={roll_c:+.1f} pitch={pitch_c:+.1f} "
                                  f"yawRate={math.degrees(yaw_rate):+.0f} "
                                  f"thr={thrust:.2f}")
                        log.row(
                            mode=mav.flightmode, active=1, phase=phase,
                            tag=1, tag_id=tag.tag_id,
                            x=round(tx, 4), y=round(ty, 4), z=round(tz, 4),
                            yaw_err_deg=round(tag_yaw, 2),
                            centred=int(centred), aligned=int(aligned),
                            roll_cmd_deg=round(roll_c, 2),
                            pitch_cmd_deg=round(pitch_c, 2),
                            target_yaw_deg=round(target_yaw_deg % 360, 2),
                            cmd_yaw_rate_degs=round(math.degrees(yaw_rate), 2),
                            thrust=thrust,
                            heading_deg=round(math.degrees(heading_rads) % 360, 2),
                            meas_yaw_rate_degs=round(math.degrees(meas_yawspeed), 2),
                            roll_meas_deg=round(math.degrees(meas_roll), 2),
                            pitch_meas_deg=round(math.degrees(meas_pitch), 2),
                            alt_m=round(alt_m, 2) if alt_m == alt_m else "",
                            landed=gate.name, fc_armed=int(gate.motors_armed),
                        )
                    last_send = now

                if draw:
                    corners = tag.corners.astype(int)
                    for i in range(4):
                        cv2.line(frame, tuple(corners[i]),
                                 tuple(corners[(i + 1) % 4]), (0, 255, 0), 2)
                    c = tuple(tag.center.astype(int))
                    cv2.circle(frame, c, 5, (0, 0, 255), -1)
                    flight_video.draw_crosshair(frame)
                    cv2.arrowedLine(frame,
                                    (frame.shape[1] // 2, frame.shape[0] // 2),
                                    c, (0, 255, 255), 2, tipLength=0.2)
                    cv2.putText(frame, f"ID{tag.tag_id} x={tx:+.2f} y={ty:+.2f} z={tz:.2f}",
                                (c[0] + 10, c[1] - 10), cv2.FONT_HERSHEY_SIMPLEX,
                                0.6, (255, 0, 0), 2)

            else:
                if do_send and not landing:
                    lost_for = now - last_seen
                    close_when_lost = (last_tz is not None
                                       and last_tz <= COMMIT_ALT_M
                                       and last_centred)
                    if close_when_lost and lost_for >= COMMIT_LOST_S:
                        # Lost while low and centred: it overflowed the frame.
                        landing = True
                        log.event(f">>> Tag lost {lost_for:.1f}s at low "
                                  f"z~{last_tz:.2f} m, was centred -- too "
                                  f"close to see it; handing off to "
                                  f"{LAND_MODE} for touchdown.")
                        set_mode(mav, LAND_MODE, log)
                    else:
                        # Otherwise hover level and hold heading.
                        send_attitude(mav, 0.0, 0.0, math.degrees(heading_rads),
                                      0.0, HOVER_THRUST)
                        z_txt = f"{last_tz:.2f}" if last_tz is not None else "?"
                        log.event(f"[HOLD] tag lost {lost_for:.1f}s (last "
                                  f"z~{z_txt} m) -- hovering level")
                        log.row(
                            mode=mav.flightmode, active=1, phase="HOLD",
                            tag=0,
                            roll_cmd_deg=0.0, pitch_cmd_deg=0.0,
                            target_yaw_deg=round(math.degrees(heading_rads) % 360, 2),
                            cmd_yaw_rate_degs=0.0, thrust=HOVER_THRUST,
                            heading_deg=round(math.degrees(heading_rads) % 360, 2),
                            meas_yaw_rate_degs=round(math.degrees(meas_yawspeed), 2),
                            roll_meas_deg=round(math.degrees(meas_roll), 2),
                            pitch_meas_deg=round(math.degrees(meas_pitch), 2),
                            alt_m=round(alt_m, 2) if alt_m == alt_m else "",
                            landed=gate.name, fc_armed=int(gate.motors_armed),
                        )
                    prev["t"] = None
                    last_send = now

            if draw:
                # t= matches the CSV's t column.
                status = ("LAND (FC)" if landing else
                          "ACTIVE" if active else
                          "waiting for GUIDED_NOGPS" if armed else "not armed")
                if tag is not None:
                    tag_line = (f"ID{tag.tag_id}  x={tx:+.2f} y={ty:+.2f} "
                                f"z={tz:.2f}m")
                else:
                    tag_line = ("NO TAG" if not last_seen else
                                f"NO TAG ({now - last_seen:.1f}s)")
                flight_video.draw_status(frame, [
                    f"LandOnAprilTag  t={log.elapsed():6.1f}s",
                    f"mode={mav.flightmode}  {status}",
                    tag_line,
                    f"alt={alt_m:.2f}m" if alt_m == alt_m else "alt=?",
                ])
                if video is not None:
                    video.write(frame)
                if show_window:
                    cv2.imshow("Land-on-AprilTag", frame)
                    if cv2.waitKey(1) & 0xFF == ord('q'):
                        break

            time.sleep(0.005)

    except KeyboardInterrupt:
        log.event(">>> Ctrl-C -- stopping.")
    except Exception:
        log.exception("in main loop")
        raise
    finally:
        camera.stop()
        if video is not None:
            video.close()
        if show_window:
            cv2.destroyAllWindows()
        log.event("Logs: %s | %s", log.log_path.name, log.csv_path.name)
        log.close()


if __name__ == "__main__":
    main()
