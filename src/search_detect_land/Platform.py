"""
Platform -- WHERE the flight code is running: the real quad, or the simulator.

This is the one file that knows the difference. Everything else -- detector,
controller, safety gates, logging -- is the same code in both places, which is
the whole point: what you test in the sim is what flies.

    python missions/LandOnAprilTag.py           # real: Pi camera, /dev/ttyAMA0
    python missions/LandOnAprilTag.py --sim     # sim:  Gazebo camera, SITL over TCP

`--sim` works on every script that takes --config/--profile (LandOnAprilTag,
CenterOnAprilTag, WatchAprilTag, BenchDryRun, BenchTiltProbe), because
FlightConfig adds it.

What a platform decides
-----------------------
  CAMERA              "pi" -> camera/pi.py, "sim" -> camera/sim.py
  CONNECTION_STRING   where the flight controller is
  BAUD_RATE           serial speed (ignored for tcp:/udp: links)
  SIM_CAMERA_*        sim only -- see camera/sim.py

How it combines with flight.toml
--------------------------------
  real: LandOnAprilTag.py takes its CAMERA / CONNECTION_STRING / BAUD_RATE
        defaults from PLATFORMS["real"] below, and flight.toml may override
        connection_string / baud_rate as before.
  sim:  flight.toml (and --profile) is applied first, as normal -- so your
        tuning flies in the sim too -- and THEN this file's sim values are laid
        on top. The sim never flies a serial port a config file named.

        And the reverse: a bench tool saving flight.toml ('c') during a --sim
        run does NOT write the sim connection into it (FlightConfig.save keeps
        the file's own values for PLATFORM_KEYS). Otherwise one tuning session
        in the sim would point the real quad at 127.0.0.1 next flight.

Nothing here imports cv2, picamera2, gz or pymavlink at module level --
FlightConfig imports this file, and must stay light.
"""

PLATFORMS = {
    "real": {
        "CAMERA": "pi",
        # Pi 5 UART (GPIO 14/15) <-> FC SERIAL6, MAVLink2.
        "CONNECTION_STRING": "/dev/ttyAMA0",
        "BAUD_RATE": 115200,
    },
    "sim": {
        "CAMERA": "sim",
        # ArduPilot SITL's SERIAL1 port. SITL serves SERIAL0 on tcp:5760 (which
        # MAVProxy takes when started by sim_vehicle.py) and SERIAL1 on
        # tcp:5762, so connecting here does not depend on MAVProxy at all and
        # cannot fight it for the link -- just as the Pi has its own UART
        # rather than sharing the radio's.
        "CONNECTION_STRING": "tcp:127.0.0.1:5762",
        "BAUD_RATE": 115200,
        # The downward camera on the mark4_7in model (`pixi run mark4`):
        # 2304x1296, HFOV 67.7 deg like the calibrated IMX708, mounted like
        # the real one (image right = body left, image down = body front).
        "SIM_CAMERA_TOPIC": ("/world/mark4_runway/model/mark4_7in/link/"
                             "base_link/sensor/camera/image"),
        # Put back the delay a PC does not have. The real loop (README: "Loop
        # delay, not gain") closes through ~309 ms of dead time at 5.6 Hz,
        # ~125 ms of it the Pi's detect(). A PC detects in a few ms, so hold
        # each frame back ~that long and cap the rate at the real loop's, or
        # the sim flies a faster loop with less lag and flatters the gains.
        "SIM_CAMERA_DELAY_S": 0.125,
        "SIM_CAMERA_RATE_HZ": 5.6,      # 0 = every frame Gazebo renders
        "SIM_CAMERA_TIMEOUT_S": 15.0,   # wait this long for Gazebo, then refuse
    },
}

# flight.toml keys that a platform owns -- see "How it combines" above.
PLATFORM_KEYS = ("connection_string", "baud_rate")


def apply(module, name, log=None):
    """Lay platform `name`'s values onto `module` (normally LandOnAprilTag)."""
    if name not in PLATFORMS:
        raise ValueError(f"unknown platform {name!r} "
                         f"(expected one of {', '.join(PLATFORMS)})")
    for key, value in PLATFORMS[name].items():
        setattr(module, key, value)
    module.PLATFORM = name
    say = log.event if log is not None else print
    say(f"Platform: {name.upper()} -- camera={module.CAMERA}, "
        f"link={module.CONNECTION_STRING}")


def open_camera(cfg, log=None):
    """The camera for cfg.CAMERA, constructed but NOT started.

        camera = Platform.open_camera(L, log).start()

    Imported here, not at the top, so a sim run never needs picamera2 and a Pi
    run never needs gz-transport.
    """
    kind = getattr(cfg, "CAMERA", "pi")
    if kind == "pi":
        from search_detect_land.camera.pi import PiCamera
        return PiCamera(cfg, log)
    if kind == "sim":
        from search_detect_land.camera.sim import SimCamera
        return SimCamera(cfg, log)
    raise ValueError(f"unknown CAMERA {kind!r} (expected 'pi' or 'sim')")
