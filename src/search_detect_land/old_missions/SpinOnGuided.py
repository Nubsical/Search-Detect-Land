"""Spin slowly in GUIDED_NOGPS: the minimal test that attitude commands work.

Flip ch6 up (GUIDED_NOGPS) and it yaws at YAW_RATE_DEGS while holding level
and altitude; flip it down (STABILIZE) to stop and take over. It won't spin
until it has seen a non-GUIDED_NOGPS mode since starting. The quad must be
armed and airborne. Depends only on pymavlink.

The CSV logs commanded vs measured yaw rate, so a flat measured rate means
the FC is discarding the commands. Debugging history and the checklist of
other causes: docs/old_missions.md.
"""

from pymavlink import mavutil
import math
import time

from search_detect_land import flight_log
from search_detect_land.comms import GroundGate, check_tx_path, request_message_interval

CONNECTION_STRING = '/dev/ttyAMA0'
BAUD_RATE = 115200

TARGET_MODE = 'GUIDED_NOGPS'

YAW_RATE_DEGS = 45                       # ~1 rotation / 8 s
YAW_RATE_RADS = math.radians(YAW_RATE_DEGS)

SEND_HZ = 10                             # well inside GUID_TIMEOUT (3 s)
SEND_PERIOD = 1.0 / SEND_HZ

# Must be 0: ArduPilot discards a partial body-rate mask.
TYPE_MASK = 0

HOVER_THRUST = 0.5                       # climb rate 0 (hold altitude)

STATUS_HZ = 2                            # status line rate while spinning
STATUS_PERIOD = 1.0 / STATUS_HZ

# ArduPilot doesn't need a companion heartbeat, and with FS_GCS_ENABLE on it
# would make this script's death trigger the GCS failsafe.
SEND_HEARTBEAT = False


def level_quaternion_at_yaw(yaw_rads):
    """(w, x, y, z) for zero roll, zero pitch, heading `yaw_rads`."""
    half = yaw_rads * 0.5
    return [math.cos(half), 0.0, 0.0, math.sin(half)]


def send_spin_command(mav, target_yaw_rads, yaw_rate_rads):
    """Command level attitude at heading `target_yaw_rads`, holding altitude.

    The caller walks the heading forward; yaw_rate_rads is feed-forward.
    """
    mav.mav.set_attitude_target_send(
        0,                       # time_boot_ms (0 is fine)
        mav.target_system,
        mav.target_component,
        TYPE_MASK,
        level_quaternion_at_yaw(target_yaw_rads),
        0.0,                     # body_roll_rate  -> hold level
        0.0,                     # body_pitch_rate -> hold level
        yaw_rate_rads,           # body_yaw_rate   -> the spin (feed-forward)
        HOVER_THRUST,            # thrust -> climb rate (0.5 = hold alt)
    )


def main():
    log = flight_log.open_log("SpinOnGuided")
    log.config(YAW_RATE_DEGS=YAW_RATE_DEGS, SEND_HZ=SEND_HZ,
               TYPE_MASK=TYPE_MASK, HOVER_THRUST=HOVER_THRUST,
               TARGET_MODE=TARGET_MODE, CONNECTION=CONNECTION_STRING,
               BAUD=BAUD_RATE)

    log.event(f"Connecting to {CONNECTION_STRING} @ {BAUD_RATE} ...")
    mav = mavutil.mavlink_connection(CONNECTION_STRING, baud=BAUD_RATE)
    mav.wait_heartbeat()
    log.event(f"Heartbeat: system {mav.target_system}, "
              f"component {mav.target_component}")

    if not check_tx_path(mav, log, HOVER_THRUST):
        log.event("Refusing to continue -- fix the link first, or the spin can "
                  "never work no matter what the mode says.")
        return

    request_message_interval(mav, mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE, 10)
    gate = GroundGate(log)
    gate.request(mav)

    log.event(f"FC reports flight mode: '{mav.flightmode}'  "
              f"(spin triggers on '{TARGET_MODE}')")
    log.event("Flip channel-6 UP -> GUIDED_NOGPS -> spin starts.  "
              "DOWN/MIDDLE -> STABILIZE -> spin stops.")
    log.event("Vehicle must be ARMED (your 2-pos switch) for motors to "
              "actually turn.")
    log.event("Vehicle must also be AIRBORNE -- while the FC still believes "
              "it is landed it runs ground handling instead of the "
              "attitude controller.")
    log.event("Waiting to see a non-GUIDED_NOGPS mode once before the spin "
              "can trigger...")

    spinning = False
    armed = False               # seen a non-GUIDED_NOGPS mode since startup?
    warned_unarmed = False
    last_send = 0.0
    last_status = 0.0
    last_heartbeat = 0.0
    sent = 0

    measured_yaw_rads = 0.0     # ATTITUDE.yawspeed (rate)
    measured_heading = 0.0      # ATTITUDE.yaw (absolute, rad)
    measured_roll = 0.0         # ATTITUDE.roll
    measured_pitch = 0.0        # ATTITUDE.pitch
    alt_m = float('nan')        # VFR_HUD.alt

    # Heading target, seeded from the measured heading when a spin starts.
    target_yaw = 0.0

    while True:
        # Drain MAVLink (keeps mav.flightmode current) without blocking.
        while True:
            msg = mav.recv_match(blocking=False)
            if msg is None:
                break
            gate.observe(msg)
            mtype = msg.get_type()
            if mtype == 'ATTITUDE':
                measured_yaw_rads = msg.yawspeed
                measured_heading = msg.yaw
                measured_roll = msg.roll
                measured_pitch = msg.pitch
            elif mtype == 'VFR_HUD':
                alt_m = msg.alt

        now = time.monotonic()

        if SEND_HEARTBEAT and (now - last_heartbeat) >= 1.0:
            mav.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            last_heartbeat = now

        in_target = (mav.flightmode == TARGET_MODE)

        if not in_target:
            if not armed:
                armed = True
                log.event(f">>> Saw '{mav.flightmode}' (switch down/middle) "
                          f"-- armed. A later {TARGET_MODE} will now trigger "
                          f"the spin.")
            if spinning:
                spinning = False
                gate.reset()
                log.event(f">>> Mode is {mav.flightmode} -- stopping "
                          f"(FC ignores our commands outside {TARGET_MODE}). "
                          f"Sent {sent} commands.")
        else:
            if armed:
                if not spinning:
                    spinning = True
                    sent = 0
                    target_yaw = measured_heading
                    last_send = now
                    log.event(f">>> Mode is {TARGET_MODE} and armed -- "
                              f"starting slow spin ({YAW_RATE_DEGS} deg/s) "
                              f"from heading "
                              f"{math.degrees(measured_heading):.0f} deg")
                    gate.on_active("spin")
            elif not warned_unarmed:
                warned_unarmed = True
                log.event(f">>> In {TARGET_MODE} but NOT armed (started with "
                          f"the switch already up). Flip to STABILIZE, then "
                          f"back, to trigger.")

        if spinning and (now - last_send) >= SEND_PERIOD:
            dt = now - last_send
            target_yaw = (target_yaw + YAW_RATE_RADS * dt) % (2.0 * math.pi)
            send_spin_command(mav, target_yaw, YAW_RATE_RADS)
            sent += 1
            last_send = now

            # One CSV row per command sent.
            log.row(
                    mode=mav.flightmode, active=1, phase="spin",
                    target_yaw_deg=round(math.degrees(target_yaw) % 360, 2),
                    cmd_yaw_rate_degs=YAW_RATE_DEGS,
                    thrust=HOVER_THRUST, sent=sent,
                    heading_deg=round(math.degrees(measured_heading) % 360, 2),
                    meas_yaw_rate_degs=round(math.degrees(measured_yaw_rads), 2),
                    roll_meas_deg=round(math.degrees(measured_roll), 2),
                    pitch_meas_deg=round(math.degrees(measured_pitch), 2),
                    alt_m=round(alt_m, 2) if alt_m == alt_m else "",
                    landed=gate.name,
                    fc_armed=int(gate.motors_armed),
            )

        if spinning and (now - last_status) >= STATUS_PERIOD:
            measured_degs = math.degrees(measured_yaw_rads)
            log.event(f"[spin] sent={sent:<5d} cmd={YAW_RATE_DEGS:+.0f} deg/s  "
                      f"meas={measured_degs:+6.1f} deg/s  "
                      f"hdg={math.degrees(measured_heading) % 360:5.1f}->"
                      f"{math.degrees(target_yaw) % 360:5.1f}  "
                      f"landed={gate.name}  "
                      f"motors={'ARMED' if gate.motors_armed else 'disarmed'}  "
                      f"alt={alt_m:.2f}m")
            gate.poll()
            last_status = now

        time.sleep(0.02)


if __name__ == "__main__":
    main()
