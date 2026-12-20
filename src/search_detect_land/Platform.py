"""Real quad vs simulator: the one file that knows the difference.

`--sim` (added by config.config_args) swaps in the "sim" values below after
flight.toml has been applied. Everything else runs the same code on both.
See docs/simulation.md.
"""

PLATFORMS = {
    "real": {
        "CAMERA": "pi",
        # Pi 5 UART (GPIO 14/15) <-> FC SERIAL6.
        "CONNECTION_STRING": "/dev/ttyAMA0",
        "BAUD_RATE": 115200,
    },
    "sim": {
        "CAMERA": "sim",
        # SITL's SERIAL1 (MAVProxy uses SERIAL0 on 5760).
        "CONNECTION_STRING": "tcp:127.0.0.1:5762",
        "BAUD_RATE": 115200,
        # Downward camera on the mark4_7in model, matching the real one.
        "SIM_CAMERA_TOPIC": ("/world/mark4_runway/model/mark4_7in/link/"
                             "base_link/sensor/camera/image"),
        # Mimic the Pi's ~125 ms detect() latency. 0 = none.
        "SIM_CAMERA_DELAY_S": 0.125,
        # 0 = every frame Gazebo renders (15 Hz). 5.6 = the Pi's loop rate.
        "SIM_CAMERA_RATE_HZ": 0,
        "SIM_CAMERA_TIMEOUT_S": 15.0,   # wait this long for Gazebo, then refuse
    },
}

# flight.toml keys the platform owns; config.save never writes the sim's values.
PLATFORM_KEYS = ("connection_string", "baud_rate")


def apply(module, name, log=None):
    """Set platform `name`'s values on `module`."""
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
    """The camera for cfg.CAMERA, not yet started.

    Imported lazily so the sim never needs picamera2 and the Pi never needs gz.
    """
    kind = getattr(cfg, "CAMERA", "pi")
    if kind == "pi":
        from search_detect_land.camera.pi import PiCamera
        return PiCamera(cfg, log)
    if kind == "sim":
        from search_detect_land.camera.sim import SimCamera
        return SimCamera(cfg, log)
    raise ValueError(f"unknown CAMERA {kind!r} (expected 'pi' or 'sim')")
