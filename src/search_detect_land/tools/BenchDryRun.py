"""Bench dry run of LandOnAprilTag's controller. Sends nothing to the FC.

Runs the real controller against the live camera and shows the detected tag,
its pose, and the roll/pitch/yaw-rate/thrust the flight script would send.
Use it to check detection, verify the yaw sign (rotate the tag: yawRate must
reduce yawErr), tune gains live, and save them to flight.toml ('c').

The roll/pitch translation sign needs motion to confirm: use BenchTiltProbe.

Keys:
  r  toggle INVERT_ROLL      p  toggle INVERT_PITCH
  s  toggle SWAP_XY          y  toggle INVERT_YAW
  [ ]  KP_TILT  -/+          - =  KD_TILT  -/+
  ; '  KP_YAW   -/+          , .  MAX_TILT_DEG  -/+
  c  SAVE to flight.toml     q  quit (prints config, does NOT save)
"""

import argparse
import sys
import math
import time
from pathlib import Path

import cv2

from search_detect_land.old_missions import LandOnAprilTag as L
from search_detect_land import Platform
from search_detect_land import config


def print_config():
    print("\n" + "=" * 60)
    print("Current values (press 'c' to write them to flight.toml):")
    print(f"  INVERT_ROLL  = {L.INVERT_ROLL}")
    print(f"  INVERT_PITCH = {L.INVERT_PITCH}")
    print(f"  SWAP_XY      = {L.SWAP_XY}")
    print(f"  INVERT_YAW   = {L.INVERT_YAW}")
    print(f"  KP_TILT      = {L.KP_TILT:.2f}")
    print(f"  KD_TILT      = {L.KD_TILT:.2f}")
    print(f"  KP_YAW       = {L.KP_YAW:.2f}")
    print(f"  MAX_TILT_DEG = {L.MAX_TILT_DEG:.2f}")
    print("=" * 60 + "\n")


def save_config(args):
    """Write the live values to flight.toml. Never raises."""
    print_config()
    try:
        config.save(L, path=args.config, profile=args.profile)
    except Exception as exc:
        print(f"!! Could not write the config ({exc}). Nothing was changed; "
              f"the values above are still what this session is using.")


def parse_args(argv=None):
    p = argparse.ArgumentParser(
        description="Dry-run the real controller against the live camera. "
                    "Sends NOTHING to the flight controller.")
    return config.config_args(p).parse_args(argv)


def main(args=None):
    args = args if args is not None else parse_args()

    # Start from the same values the flight scripts would load.
    try:
        config.load_from_args(args, None, L)
    except config.ConfigError as exc:
        print(f"!! Bad config:\n{exc}")
        return

    camera = Platform.open_camera(L).start()
    camera_params = camera.camera_params
    detector = L.build_detector()
    print("DRY-RUN -- NO COMMANDS ARE SENT TO THE FC. Press 'q' to quit.")
    print_config()

    prev = {"x": 0.0, "y": 0.0, "t": None}
    last = time.time()

    try:
        while True:
            shot = camera.read(want_color=True)
            frame, gray = shot.color, shot.gray
            results = detector.detect(gray, estimate_tag_pose=True,
                                      camera_params=camera_params, tag_size=L.TAG_SIZE)

            tag = None
            for r in results:
                if L.TARGET_TAG_ID is None or r.tag_id == L.TARGET_TAG_ID:
                    tag = r
                    break

            h, w = frame.shape[:2]
            cx_img, cy_img = w // 2, h // 2
            cv2.drawMarker(frame, (cx_img, cy_img), (200, 200, 200),
                           cv2.MARKER_CROSS, 20, 1)

            now = time.time()
            dt = now - last
            last = now

            if tag is not None:
                tx, ty, tz = tag.pose_t.flatten()
                _, _, tag_yaw = L.rotation_matrix_to_euler_angles(tag.pose_R)
                roll_c, pitch_c, yaw_rate, centred, aligned = L.compute_command(
                    tx, ty, tz, tag_yaw, prev, dt)

                # Draw the tag outline + a WANT arrow (centre -> tag centre).
                corners = tag.corners.astype(int)
                for i in range(4):
                    cv2.line(frame, tuple(corners[i]),
                             tuple(corners[(i + 1) % 4]), (0, 255, 0), 2)
                tc = tuple(tag.center.astype(int))
                cv2.circle(frame, tc, 5, (0, 0, 255), -1)
                cv2.arrowedLine(frame, (cx_img, cy_img), tc, (0, 255, 255), 2,
                                tipLength=0.2)

                sat = "  <-- CLAMPED" if (abs(roll_c) >= L.MAX_TILT_DEG - 1e-3 or
                                          abs(pitch_c) >= L.MAX_TILT_DEG - 1e-3) else ""
                print(f"x={tx:+.2f} y={ty:+.2f} z={tz:.2f}m yawErr={tag_yaw:+6.1f} "
                      f"-> roll={roll_c:+5.1f} pitch={pitch_c:+5.1f} "
                      f"yawRate={math.degrees(yaw_rate):+5.0f} "
                      f"centred={int(centred)} aligned={int(aligned)}{sat}")

                lines = [
                    f"ID{tag.tag_id} x={tx:+.2f} y={ty:+.2f} z={tz:.2f}m",
                    f"yawErr={tag_yaw:+.1f}  roll={roll_c:+.1f} pitch={pitch_c:+.1f}",
                    f"centred={int(centred)} aligned={int(aligned)}{sat}",
                ]
                for i, txt in enumerate(lines):
                    cv2.putText(frame, txt, (10, 24 + i * 22),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 0), 2)
            else:
                prev["t"] = None
                cv2.putText(frame, "no tag", (10, 24),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

            flags = (f"R:{int(L.INVERT_ROLL)} P:{int(L.INVERT_PITCH)} "
                     f"SWAP:{int(L.SWAP_XY)} Y:{int(L.INVERT_YAW)} | "
                     f"KP{L.KP_TILT:.1f} KD{L.KD_TILT:.1f} "
                     f"KPy{L.KP_YAW:.1f} MAX{L.MAX_TILT_DEG:.0f}")
            cv2.putText(frame, flags, (10, h - 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
            cv2.putText(frame, "DRY-RUN: NO COMMANDS SENT", (10, h - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 165, 255), 2)

            cv2.imshow("BenchDryRun (no commands sent)", frame)
            k = cv2.waitKey(1) & 0xFF
            if k == ord('q'):
                break
            elif k == ord('r'):
                L.INVERT_ROLL = not L.INVERT_ROLL
            elif k == ord('p'):
                L.INVERT_PITCH = not L.INVERT_PITCH
            elif k == ord('s'):
                L.SWAP_XY = not L.SWAP_XY
            elif k == ord('y'):
                L.INVERT_YAW = not L.INVERT_YAW
            elif k == ord('['):
                L.KP_TILT = max(0.0, L.KP_TILT - 0.5)
            elif k == ord(']'):
                L.KP_TILT += 0.5
            elif k == ord('-'):
                L.KD_TILT = max(0.0, L.KD_TILT - 0.5)
            elif k == ord('='):
                L.KD_TILT += 0.5
            elif k == ord(';'):
                L.KP_YAW = max(0.0, L.KP_YAW - 0.1)
            elif k == ord("'"):
                L.KP_YAW += 0.1
            elif k == ord(','):
                L.MAX_TILT_DEG = max(1.0, L.MAX_TILT_DEG - 1.0)
            elif k == ord('.'):
                L.MAX_TILT_DEG += 1.0
            elif k == ord('c'):
                save_config(args)

    finally:
        camera.stop()
        cv2.destroyAllWindows()
        print_config()


if __name__ == "__main__":
    main()
