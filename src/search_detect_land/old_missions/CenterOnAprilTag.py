"""Centre over an AprilTag and hold altitude. Never descends or lands.

LandOnAprilTag without the descent: while the FC is in GUIDED_NOGPS (ch6 up)
it tilts to centre over the tag and yaws to face its front, with thrust fixed
at HOVER_THRUST. Use it to prove centring in the air before trusting Land.

Detector, controller, gains and sign conventions all come from
LandOnAprilTag (`L`), so both scripts fly the same values. Same safety gate:
flip ch6 down to take over; it won't act until it has seen a non-GUIDED_NOGPS
mode since starting.

    python3 old_missions/CenterOnAprilTag.py              # record, no window over SSH
    python3 old_missions/CenterOnAprilTag.py --no-video   # logs only
"""

import argparse
import sys
import math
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


# "TAG DETECTED / LOST" console reporting, shown even when not commanding.
TAG_LOST_GRACE_S = 1.0      # miss the tag this long before calling it lost
NO_TAG_NOTE_S = 5.0         # while no tag is in view, say so this often


def parse_args(argv=None):
    p = argparse.ArgumentParser(
        description="Centre over an AprilTag while holding altitude "
                    "(never descends, never lands).")
    return config.config_args(L.view_args(p)).parse_args(argv)


def main(args=None):
    args = args if args is not None else parse_args()
    log = flight_log.open_log("CenterOnAprilTag")

    try:
        config.load_from_args(args, log, L)
    except config.ConfigError as exc:
        log.event("!! Bad config -- refusing to fly on settings we cannot "
                  "parse:\n%s", exc)
        log.close()
        return

    show_window, video = L.open_view(args, log)
    draw = show_window or (video is not None)

    log.config(TYPE_MASK=L.TYPE_MASK, HOVER_THRUST=L.HOVER_THRUST,
               KP_TILT=L.KP_TILT, KD_TILT=L.KD_TILT,
               DEROTATE=L.DEROTATE,
               MAX_TILT_DEG=L.MAX_TILT_DEG, KP_YAW=L.KP_YAW,
               MAX_YAW_RATE_DEGS=L.MAX_YAW_RATE_DEGS,
               INVERT_ROLL=L.INVERT_ROLL, INVERT_PITCH=L.INVERT_PITCH,
               SWAP_XY=L.SWAP_XY, INVERT_YAW=L.INVERT_YAW,
               CENTRE_TOL_M=L.CENTRE_TOL_M, YAW_TOL_DEG=L.YAW_TOL_DEG,
               SHOW_WINDOW=show_window, RECORD_VIDEO=(video is not None))

    mav = comms.connect(L, log)

    if not L.check_tx_path(mav, log, L.HOVER_THRUST):
        log.event("Refusing to continue -- fix the link first.")
        if video is not None:
            video.close()
        log.close()
        return

    log.event(f"FC reports flight mode: '{mav.flightmode}' "
              f"(control triggers on '{L.TARGET_MODE}')")
    log.event("Flip channel-6 UP -> GUIDED_NOGPS -> centre-over-tag starts "
              "(HOLDS ALTITUDE).  DOWN/MIDDLE -> STABILIZE -> hands back.")
    log.event("This script NEVER descends -- it only centres + yaw-aligns.")
    log.event("Waiting to see a non-GUIDED_NOGPS mode once before control can "
              "trigger...")

    camera = Platform.open_camera(L, log).start()
    camera_params = camera.camera_params
    detector = L.build_detector()

    active = False          # are we currently commanding the vehicle?
    armed = False           # seen a non-GUIDED_NOGPS mode since startup?
    warned_unarmed = False
    last_send = 0.0
    last_seen = 0.0         # time we last had a valid tag
    tag_visible = False     # is the tag currently considered in view?
    last_no_tag_note = 0.0  # last "still nothing" line, so it can't flood
    prev = {"x": 0.0, "y": 0.0, "t": None}
    heading_rads = None     # ATTITUDE.yaw -- send_attitude needs it
    warned_no_heading = False
    meas_roll = meas_pitch = meas_yawspeed = 0.0
    # Shown on the video overlay.
    hud_phase = "IDLE"
    hud_cmd = ""

    L.request_message_interval(mav, mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE,
                               L.SEND_HZ)
    gate = L.GroundGate(log)
    gate.request(mav)

    try:
        while True:
            # Drain MAVLink (keeps mav.flightmode current) without blocking.
            while True:
                msg = mav.recv_match(blocking=False)
                if msg is None:
                    break
                gate.observe(msg)
                if msg.get_type() == 'ATTITUDE':
                    heading_rads = msg.yaw
                    meas_roll = msg.roll
                    meas_pitch = msg.pitch
                    meas_yawspeed = msg.yawspeed

            gate.poll()
            in_target = (mav.flightmode == L.TARGET_MODE)

            if not in_target:
                if not armed:
                    armed = True
                    log.event(f">>> Saw '{mav.flightmode}' (switch down/"
                              f"middle) -- armed. A later {L.TARGET_MODE} "
                              f"will now trigger centring.")
                if active:
                    active = False
                    prev["t"] = None
                    gate.reset()
                    log.event(f">>> Mode is {mav.flightmode} -- stopping "
                              f"(FC ignores our commands outside "
                              f"{L.TARGET_MODE})")
            else:
                if armed and not active:
                    active = True
                    log.event(f">>> Mode is {L.TARGET_MODE} and armed -- "
                              f"searching for tag, then centre / align "
                              f"(holding altitude).")
                    gate.on_active("centring")
                elif not armed and not warned_unarmed:
                    warned_unarmed = True
                    log.event(f">>> In {L.TARGET_MODE} but NOT armed (started "
                              f"with the switch already up). Flip to "
                              f"STABILIZE, then back, to trigger.")

            shot = camera.read(want_color=draw)
            frame, gray = shot.color, shot.gray
            results = detector.detect(gray, estimate_tag_pose=True,
                                      camera_params=camera_params, tag_size=L.TAG_SIZE)

            tag = None
            for r in results:
                if L.TARGET_TAG_ID is None or r.tag_id == L.TARGET_TAG_ID:
                    tag = r
                    break

            now = time.time()
            do_send = active and (now - last_send) >= L.SEND_PERIOD

            if do_send and heading_rads is None:
                do_send = False
                if not warned_no_heading:
                    warned_no_heading = True
                    log.event("!! No ATTITUDE from the FC yet -- not "
                              "commanding (cannot build a heading target).")

            if tag is not None:
                tx, ty, tz = tag.pose_t.flatten()
                _, _, tag_yaw = L.rotation_matrix_to_euler_angles(tag.pose_R)
                last_seen = now

                # Log once when the tag appears, not every frame.
                if not tag_visible:
                    tag_visible = True
                    log.event(f">>> TAG ID{tag.tag_id} DETECTED  x={tx:+.2f} "
                              f"y={ty:+.2f} z={tz:.2f}m yawErr={tag_yaw:+.1f}deg")

                if do_send:
                    dt = L.SEND_PERIOD if prev["t"] is None else (now - last_send)
                    roll_c, pitch_c, yaw_rate, centred, aligned = L.compute_command(
                        tx, ty, tz, tag_yaw, prev, dt,
                        roll_deg=math.degrees(meas_roll),
                        pitch_deg=math.degrees(meas_pitch))

                    # Heading target = measured heading + this cycle's turn.
                    target_yaw_deg = math.degrees(heading_rads + yaw_rate * dt)
                    L.send_attitude(mav, roll_c, pitch_c, target_yaw_deg,
                                    yaw_rate, L.HOVER_THRUST)
                    last_send = now

                    status = "PARKED" if (centred and aligned) else "CENTRE"
                    hud_phase = status
                    hud_cmd = (f"cmd roll={roll_c:+.1f} pitch={pitch_c:+.1f} "
                               f"yawRate={math.degrees(yaw_rate):+.0f}deg/s")
                    log.row(
                        mode=mav.flightmode, active=1, phase=status,
                        tag=1, tag_id=tag.tag_id,
                        x=round(tx, 4), y=round(ty, 4), z=round(tz, 4),
                        yaw_err_deg=round(tag_yaw, 2),
                        centred=int(centred), aligned=int(aligned),
                        roll_cmd_deg=round(roll_c, 2),
                        pitch_cmd_deg=round(pitch_c, 2),
                        target_yaw_deg=round(target_yaw_deg % 360, 2),
                        cmd_yaw_rate_degs=round(math.degrees(yaw_rate), 2),
                        thrust=L.HOVER_THRUST,
                        heading_deg=round(math.degrees(heading_rads) % 360, 2),
                        meas_yaw_rate_degs=round(math.degrees(meas_yawspeed), 2),
                        roll_meas_deg=round(math.degrees(meas_roll), 2),
                        pitch_meas_deg=round(math.degrees(meas_pitch), 2),
                        landed=gate.name, fc_armed=int(gate.motors_armed),
                    )
                    log.event(f"[{status}] x={tx:+.2f} y={ty:+.2f} z={tz:.2f}m "
                          f"yawErr={tag_yaw:+.1f} -> roll={roll_c:+.1f} "
                          f"pitch={pitch_c:+.1f} yawRate={math.degrees(yaw_rate):+.0f} "
                          f"thr={L.HOVER_THRUST:.2f} centred={int(centred)} "
                          f"aligned={int(aligned)}")

                if draw:
                    corners = tag.corners.astype(int)
                    for i in range(4):
                        cv2.line(frame, tuple(corners[i]),
                                 tuple(corners[(i + 1) % 4]), (0, 255, 0), 2)
                    c = tuple(tag.center.astype(int))
                    cv2.circle(frame, c, 5, (0, 0, 255), -1)
                    flight_video.draw_crosshair(frame)
                    # Arrow: the way the quad must move.
                    cv2.arrowedLine(frame, (frame.shape[1] // 2, frame.shape[0] // 2),
                                    c, (0, 255, 255), 2, tipLength=0.2)
                    cv2.putText(frame, f"ID{tag.tag_id} x={tx:+.2f} y={ty:+.2f} z={tz:.2f}",
                                (c[0] + 10, c[1] - 10), cv2.FONT_HERSHEY_SIMPLEX,
                                0.6, (255, 0, 0), 2)

            else:
                if tag_visible:
                    if (now - last_seen) >= TAG_LOST_GRACE_S:
                        tag_visible = False
                        last_no_tag_note = now
                        log.event(f">>> TAG LOST ({now - last_seen:.1f}s without "
                                  f"a detection)")
                elif (now - last_no_tag_note) >= NO_TAG_NOTE_S:
                    last_no_tag_note = now
                    log.event("... no tag in view" if last_seen else
                              "... no tag in view yet (nothing detected since "
                              "start)")

                # No tag: hover level and hold heading.
                if do_send:
                    L.send_attitude(mav, 0.0, 0.0, math.degrees(heading_rads),
                                    0.0, L.HOVER_THRUST)
                    prev["t"] = None
                    last_send = now
                    hud_phase = "HOLD"
                    hud_cmd = "cmd level, holding altitude"
                    log.event(f"[HOLD] tag lost {now - last_seen:.1f}s "
                              f"-- hovering level")
                    log.row(mode=mav.flightmode, active=1, phase="HOLD", tag=0,
                            roll_cmd_deg=0.0, pitch_cmd_deg=0.0,
                            cmd_yaw_rate_degs=0.0, thrust=L.HOVER_THRUST,
                            target_yaw_deg=round(math.degrees(heading_rads) % 360, 2),
                            heading_deg=round(math.degrees(heading_rads) % 360, 2),
                            meas_yaw_rate_degs=round(math.degrees(meas_yawspeed), 2),
                            roll_meas_deg=round(math.degrees(meas_roll), 2),
                            pitch_meas_deg=round(math.degrees(meas_pitch), 2),
                            landed=gate.name,
                            fc_armed=int(gate.motors_armed))

            if draw:
                # t= matches the CSV's t column.
                state = ("ACTIVE" if active else
                         "waiting for GUIDED_NOGPS" if armed else
                         "NOT ARMED (flick ch6 down, then up)")
                if tag is not None:
                    tag_line = (f"ID{tag.tag_id}  x={tx:+.2f} y={ty:+.2f} "
                                f"z={tz:.2f}m  yawErr={tag_yaw:+.1f}deg")
                else:
                    tag_line = ("NO TAG" if not last_seen else
                                f"NO TAG for {now - last_seen:.1f}s")
                flight_video.draw_status(frame, [
                    f"CenterOnAprilTag  t={log.elapsed():6.1f}s  [{hud_phase}]",
                    f"mode={mav.flightmode}  {state}",
                    tag_line,
                    hud_cmd,
                ])
                cv2.putText(frame, "CENTRE-ONLY: HOLDS ALTITUDE, NEVER DESCENDS",
                            (10, frame.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX,
                            0.5, (0, 165, 255), 2)
                if video is not None:
                    video.write(frame)
                if show_window:
                    cv2.imshow("Centre-on-AprilTag (holds altitude)", frame)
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
