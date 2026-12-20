"""MAVLink helpers shared by every script that talks to the flight controller.

Depends only on pymavlink (no cv2/numpy), so the lightweight diagnostics still
run on a machine without the camera stack.
"""

import time

from pymavlink import mavutil


def connect(cfg, log=None, timeout=None, purpose=None):
    """Open cfg.CONNECTION_STRING at cfg.BAUD_RATE and wait for a heartbeat.

    timeout=None waits forever. With a timeout, returns None (and closes the
    link) if no heartbeat arrives.
    """
    say = log.event if log is not None else print
    cs, baud = cfg.CONNECTION_STRING, cfg.BAUD_RATE
    say(f"Connecting to {cs} @ {baud}{f' ({purpose})' if purpose else ''} ...")
    mav = mavutil.mavlink_connection(cs, baud=baud)
    if mav.wait_heartbeat(timeout=timeout) is None:
        try:
            mav.close()
        except Exception:
            pass
        return None
    say(f"Heartbeat: system {mav.target_system}, "
        f"component {mav.target_component}")
    return mav


def request_message_interval(mav, msg_id, hz):
    """Ask the FC to stream msg_id at hz. Best effort; no ack is waited for."""
    mav.mav.command_long_send(
        mav.target_system, mav.target_component,
        mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
        msg_id, int(1e6 / hz), 0, 0, 0, 0, 0)


def read_param(mav, name, timeout=2.0):
    """Read one parameter. Returns its value, or None on timeout."""
    mav.mav.param_request_read_send(
        mav.target_system, mav.target_component, name.encode('ascii'), -1)

    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        msg = mav.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.3)
        if msg is None:
            continue
        param_id = msg.param_id
        if isinstance(param_id, bytes):
            param_id = param_id.decode('ascii', 'ignore')
        if param_id.strip('\x00') == name:
            return msg.param_value
    return None


def check_tx_path(mav, log, hover_thrust):
    """Check the Pi -> FC direction with a parameter round-trip.

    Incoming telemetry only proves FC -> Pi, so call this before commanding.
    Also logs the GUID_* params that decide what the thrust field means.
    Returns True if the FC answered.
    """
    log.event("Checking the Pi -> FC direction (parameter round-trip) ...")

    guid_options = read_param(mav, 'GUID_OPTIONS')
    if guid_options is None:
        # The first request can get lost in the FC's startup traffic.
        guid_options = read_param(mav, 'GUID_OPTIONS', timeout=3.0)

    if guid_options is None:
        log.event("!!! No reply. The FC is NOT receiving anything we send.")
        log.event("!!! Telemetry arriving proves only the FC -> Pi direction.")
        log.event("!!! Check: Pi TX -> FC RX wire, that this is the right port,")
        log.event("!!! and that the FC's SERIALn_PROTOCOL for it is MAVLink.")
        return False

    guid_timeout = read_param(mav, 'GUID_TIMEOUT')

    opts = int(guid_options)
    thrust_as_thrust = bool(opts & 8)     # GUID_OPTIONS bit 3
    log.event(f"    Pi -> FC OK.  GUID_OPTIONS={opts}  GUID_TIMEOUT="
              f"{'?' if guid_timeout is None else round(guid_timeout, 2)}")
    if thrust_as_thrust:
        log.event(f"    !! GUID_OPTIONS bit 3 set: thrust is raw THRUST, not "
                  f"climb rate. HOVER_THRUST={hover_thrust} does NOT mean "
                  f"'hold altitude' on this FC -- it means 50% throttle.")
    else:
        log.event(f"    thrust field = climb rate; HOVER_THRUST="
                  f"{hover_thrust} -> 0 m/s (note: a 0 climb rate while the FC "
                  f"still thinks it is landed means no response on the ground).")
    return True


LANDED_STATE = {
    0: 'UNDEFINED',
    1: 'ON_GROUND',
    2: 'IN_AIR',
    3: 'TAKEOFF',
    4: 'LANDING',
}


class GroundGate:
    """Tracks the FC's landed state and armed flag.

    While ArduPilot thinks it is landed and the commanded climb rate is not
    positive, it ignores attitude commands. This warns when that is why
    nothing moves.

    Usage:
        gate = GroundGate(log)
        gate.request(mav)                  # after wait_heartbeat()
        ...
        gate.observe(msg)                  # every message in the drain loop
        gate.on_active("spin")             # when control starts
        gate.poll()                        # at the status-line rate
    """

    def __init__(self, log):
        self.log = log
        self.landed_state = 0
        self.motors_armed = False
        self._warned = False

    def request(self, mav, hz=2):
        """Ask the FC to stream EXTENDED_SYS_STATE (source of landed_state)."""
        request_message_interval(
            mav, mavutil.mavlink.MAVLINK_MSG_ID_EXTENDED_SYS_STATE, hz)

    def observe(self, msg):
        """Feed every drained message. Ignores the ones it doesn't care about."""
        mtype = msg.get_type()
        if mtype == 'EXTENDED_SYS_STATE':
            self.landed_state = msg.landed_state
        elif mtype == 'HEARTBEAT':
            self.motors_armed = bool(
                msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    @property
    def on_ground(self):
        return self.landed_state == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND

    @property
    def in_air(self):
        return self.landed_state == mavutil.mavlink.MAV_LANDED_STATE_IN_AIR

    @property
    def name(self):
        return LANDED_STATE.get(self.landed_state, self.landed_state)

    def on_active(self, action="command"):
        """Call when control starts. Warns once if the FC reports ON_GROUND."""
        if self.on_ground:
            self._warned = True
            self.log.event(f">>> !! FC reports ON_GROUND -- it runs ground "
                           f"idle instead of the attitude controller, so the "
                           f"{action} will not move the vehicle until you are "
                           f"airborne.")

    def poll(self):
        """Call periodically. Logs the ON_GROUND -> IN_AIR transition."""
        if self._warned and self.in_air:
            self._warned = False
            self.log.event(">>> Now IN_AIR -- the FC will start acting on our "
                           "commands from here.")

    def reset(self):
        """Call when control stops."""
        self._warned = False
