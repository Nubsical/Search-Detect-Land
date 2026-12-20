# Simulation

The simulator (Gazebo Harmonic + ArduPilot SITL) lives in `~/gz-harmonic`;
see `SIM_NOTES.md` there for setup and `./sim.sh` usage.

Any script that uses `config.config_args` accepts `--sim`:

```bash
python old_missions/LandOnAprilTag.py           # real: Pi camera, /dev/ttyAMA0
python old_missions/LandOnAprilTag.py --sim     # sim: Gazebo camera, SITL over TCP
```

`Platform.py` is the only file that knows the difference. Everything else
(detector, controller, safety gates, logging) is the same code in both, so
what you test in the sim is what flies.

## What `--sim` changes

| Setting | Real | Sim |
|---|---|---|
| `CAMERA` | `pi` (`camera/pi.py`) | `sim` (`camera/sim.py`) |
| `CONNECTION_STRING` | `/dev/ttyAMA0` (Pi UART ↔ FC SERIAL6) | `tcp:127.0.0.1:5762` |
| `SIM_CAMERA_*` | — | see below |

- SITL serves SERIAL0 on tcp:5760 (taken by MAVProxy) and SERIAL1 on tcp:5762.
  The mission uses 5762, so it never competes with MAVProxy, just as the Pi
  has its own UART separate from the radio.
- `flight.toml` and `--profile` are applied first, so your tuning flies in the
  sim too. The sim link is applied on top.
- Saving `flight.toml` from a `--sim` run never writes the sim's link into it.

## The sim camera

`camera/sim.py` subscribes to the Gazebo camera on the `mark4_7in` model:
2304×1296, HFOV 67.7° like the calibrated IMX708, mounted the same way (image
right = body left, image down = body front).

- **Intrinsics** come from Gazebo's `camera_info`; the pinhole camera has no
  distortion, so the Pi's calibration files are not used.
- **Pixel order:** Gazebo sends RGB; it's converted to BGR to match Picamera2.
- **No exposure/focus:** `picam2` is `None`, so tools skip camera metadata.
- **`SIM_CAMERA_DELAY_S` (0.125 s):** a PC detects in a few ms; the Pi takes
  ~125 ms. Without the delay the sim flies with less lag than the real loop
  and makes the gains look better than they are. Set 0 to remove.
- **`SIM_CAMERA_RATE_HZ` (0 = off):** caps the frame rate. Set 5.6 to match the
  Pi's measured loop rate. Off, the sim runs at Gazebo's 15 Hz camera rate.
