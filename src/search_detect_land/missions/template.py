"""A blank mission: all the plumbing, none of the vision or control.

Copy this file, rename it and fill in the TODOs. As written it sends no
commands: it connects, opens the camera, reads frames, follows the flight
mode and logs one CSV row per frame.

    python missions/template.py --sim     # simulator (start ./sim.sh first)
    python missions/template.py           # real quad

Only command the vehicle while `active` is true: the FC is in
settings.TARGET_MODE (ch6 up) and some other mode was seen first.
"""

import argparse
import time

from pymavlink import mavutil

from search_detect_land import Platform, comms, config, flight_log, settings


def parse_args(argv=None):
    p = argparse.ArgumentParser(description="Blank mission template (sends nothing).")
    config.config_args(p)            # --sim, --config, --profile, --no-config
    return p.parse_args(argv)


def main(args=None):
    args = args or parse_args()
    log = flight_log.open_log("template")

    # Applies flight.toml and --sim to `settings`.
    config.load_from_args(args, log, settings)

    mav = comms.connect(settings, log)
    if not comms.check_tx_path(mav, log, hover_thrust=0.5):
        log.event("Pi -> FC round-trip FAILED -- not commanding anything.")
    comms.request_message_interval(mav, mavutil.mavlink.MAVLINK_MSG_ID_HEARTBEAT, 2)

    cam = Platform.open_camera(settings, log).start()
    fx, fy, cx, cy = cam.camera_params   # pupil_apriltags: camera_params=(fx, fy, cx, cy)

    # TODO 1 (vision setup): create your detector here, e.g. pupil_apriltags.Detector(...)

    seen_other_mode = False
    frames, t_rate, rate_hz = 0, time.time(), 0.0
    log.event("Running. Ch6 UP (%s) = your code's turn; Ctrl-C to stop.", settings.TARGET_MODE)
    try:
        while True:
            # Drain MAVLink (keeps mav.flightmode current).
            while mav.recv_match(blocking=False) is not None:
                pass
            mode = mav.flightmode
            if mode != settings.TARGET_MODE:
                seen_other_mode = True
            active = seen_other_mode and mode == settings.TARGET_MODE

            frame = cam.read(want_color=False)      # frame.gray, frame.color, frame.t
            if frame is None:
                continue
            frames += 1
            if time.time() - t_rate >= 1.0:
                rate_hz = frames / (time.time() - t_rate)
                frames, t_rate = 0, time.time()

            # TODO 2 (vision): find the tag in frame.gray -> its pose relative to the camera
            # TODO 3 (control): if active, turn that pose into a command and send it to the FC

            # Columns are listed in flight_log.FIELDS.
            log.row(mode=mode, active=int(active), loop_hz=round(rate_hz, 1))
    except KeyboardInterrupt:
        log.event("Ctrl-C -- stopping.")
    finally:
        cam.stop()
        log.close()


if __name__ == "__main__":
    main()
