# Search-Detect-Land

An autonomous quadcopter that detects AprilTag markers with an onboard camera,
estimates its position relative to them, and commands ArduPilot over MAVLink2 to
centre and land on the tag.

An old racing quad from middle school, converted. The point is hands-on
experience with hardware-software integration, computer vision, real-time
control, and embedded systems before college — in a real environment (an
isolated parking lot). While the hardware is down, development continues in a
simulator matched to the real quad (see [Simulation](#simulation)).

## Status — 2026-12-24

**Now: rewriting vision and control from scratch** in `missions/`, as a state
machine, tested in simulation. Two reasons: to understand every piece by
building it by hand rather than inheriting it, and to replace the old
single-loop, flag-driven pipeline with a structure that is easier to extend and
reason about. The old pipeline stays in `old_missions/`, runnable for
comparison. Progress so far:

- Wait-for-GUIDED_NOGPS state: done, including the "must see another mode first"
  safety gate.
- Search state: done. A tag must be seen continuously for 1 s before moving on.
- Live camera window (`viewer.py`): done; `q` quits cleanly from any state.
- Centre, descend, land: not started.

### Status of the hardware — as of 2026-09-07

**Working and verified in flight:**

- ArduPilot migration complete; `SET_ATTITUDE_TARGET` in GUIDED_NOGPS is
  confirmed accepted by the FC (the quad responds to commanded attitude).
- Perception pipeline: camera calibrated (RMS 0.56 px), tag detection at
  100% of frames at 1.5 m, pose estimation, attitude de-rotation.
- Rate-loop retune: the 10 Hz limit cycle that shook the airframe on every
  flight is gone (roll oscillation RMS 20.8 → 1.8 °/s, verified log-to-log).
- Full logging on both sides — what the Pi commanded and saw (`logs/*.csv`,
  `*.log`, annotated `*.mp4`) and what the FC recorded internally (`*.bin`).

**Was in progress:** closed-loop centring over a tag. It has flown; the yaw loop
was too aggressive and fought the tilt loop, so `MAX_YAW_RATE_DEGS` came down
45 → 25. Not yet re-flown.

**Open blockers:**

1. **IMU1 accelerometer is bad and temperature-dependent** — +1.9% error against
   gravity at 36 °C, +11.5% at 66 °C. The board self-heats ~30 °C above ambient
   while idling on the ground, so this blocked arming outright in log 85 (nine
   "Accels inconsistent" rejections, zero flights). Real fix is `INS_TCAL`
   temperature calibration; the workaround is to arm promptly after power-up.
2. **Camera needs soft-mounting** — see the vibration note below.
3. Roll/pitch sign conventions are confirmed on the bench but not yet under
   power (`BenchTiltProbe.py`, gated behind #1).

## Architecture

```
                    Raspberry Pi 5 (companion computer)
   ┌───────────────────────────────────────────────────────────────┐
   │  Camera Module 3 (IMX708, MIPI CSI)                           │
   │     └─ 2304×1296, full FOV, continuous AF, highlight-priority AE
   │            │                                                  │
   │            ▼                                                  │
   │  pupil-apriltags  tag36h11 detect()  ~125 ms                  │
   │            │                                                  │
   │            ▼                                                  │
   │  Pose estimation → tag position in camera frame (x, y, z, yaw)│
   │            │      (intrinsics from resources/calibration/)    │
   │            ▼                                                  │
   │  De-rotation: subtract z·tan(tilt) using the FC's own attitude│
   │            │   — removes the phantom offset a tilted quad sees│
   │            ▼                                                  │
   │  PD controller → commanded roll / pitch / yaw-rate / thrust   │
   └────────────┼──────────────────────────────────────────────────┘
                │  MAVLink2, SET_ATTITUDE_TARGET @ loop rate (5.6 Hz)
                │  UART /dev/ttyAMA0 ↔ FC SERIAL6, 115200
   ┌────────────▼──────────────────────────────────────────────────┐
   │  GEPRC Taker H743 — ArduCopter 4.6.3                          │
   │     GUIDED_NOGPS: attitude + climb-rate control, no position  │
   │     estimate of its own. The camera is the ONLY position ref. │
   └───────────────────────────────────────────────────────────────┘
                │  ATTITUDE / EXTENDED_SYS_STATE telemetry back up
                └──────────────────────────────────────────────────►
```

**Safety gate, in every script that commands the vehicle:** commands only apply
in GUIDED_NOGPS (channel-6 switch UP). Flip it down → STABILIZE → instant manual
control. The scripts also refuse to act until they have seen a non-GUIDED_NOGPS
mode once since starting, so a script launched with the switch already up cannot
grab a vehicle mid-flight.

There is no GPS and no optical flow. If the tag is lost, nothing is observing
position — so tag loss while high or off-centre means hover level indefinitely
and wait for the pilot, never blind-descend.

## New mission design (`missions/land_on_tag.py`)

A finite state machine. Each state is a function that runs until its exit
condition and **returns the next state**; `main()` dispatches with `match`.

```
WAIT_FOR_GUIDED_NOGPS ──► SEARCH_TAG ──► CENTER ──► DESCEND ──► LAND
         ▲                    │            │           │
         └────────────────────┴────────────┴───────────┘
                   switch leaves GUIDED_NOGPS
```

| state | does | exits when |
|---|---|---|
| `WAIT_FOR_GUIDED_NOGPS` | nothing to the FC; shows the camera | the switch goes **into** GUIDED_NOGPS after another mode has been seen |
| `SEARCH_TAG` | detects tags each frame | a tag has been seen continuously for 1 s → `CENTER`; mode leaves GUIDED_NOGPS → `WAIT` |
| `CENTER` | *(to do)* tilt toward the tag, hold height | centred and steady |
| `DESCEND` | *(to do)* descend while staying centred | low enough to hand off |
| `LAND` | *(to do)* hand off to ArduPilot's own LAND | — |

Module split:

- `missions/land_on_tag.py`: the FSM, MAVLink handling, owns the camera.
- `detect_landing_platform.py`: the AprilTag detector (`DetectLandingPlatform`).
- `viewer.py`: the camera window. Raises `QuitInputted` on `q`, caught in
  `main()`, so quitting works from inside any state's loop.
- `control.py`: placeholder for the centring/descent controller.

Each loop pass reads **one** frame and shares it (via a small `Tick` object)
with detection and the viewer, so every part of a pass works on the same image.
The camera is opened once in `main()` and stopped in its `finally`, however
the program ends (Ctrl+C, `q`, or a crash).

### Where the new design is more robust than the old one

- **Detections are debounced.** The old pipeline started commanding on the
  first frame containing a tag. The new one requires the tag continuously for
  1 s, so a single false or flickering detection can't start control.
- **Explicit states instead of flags.** The old loop tracked its phase with
  booleans (`armed`, `active`, `landing`) checked all over one long loop. Each
  new state does one job, and the transitions, including the fall-back to
  `WAIT` whenever the switch leaves GUIDED_NOGPS, are in one place.
- **Monotonic time.** Timing uses `time.monotonic()` (and each frame's capture
  time) instead of `time.time()`. The Pi has no real-time clock, so its wall
  clock can jump when NTP syncs; a monotonic clock never jumps, so timeouts
  and rates can't be thrown off mid-flight.

## Hardware

| Component | Part |
|---|---|
| Frame | Mark4 7" |
| Flight Controller | GEPRC Taker H743 (ArduCopter 4.6.3) |
| ESC | GEPRC Taker PDB, 4-in-1, 60A |
| Motors | 4× 1300KV |
| Battery | 6S LiPo, 22.2V, 1800mAh |
| Companion Computer | Raspberry Pi 5, 8GB RAM |
| Camera | Raspberry Pi Camera Module 3 (IMX708, MIPI CSI) |
| Companion Power | Geekworm X1200 UPS HAT, 2× 18650 Li-ion |

Measured hover throttle is **14.7%** — 1300KV motors on 7" props off a 6S pack
is hugely overpowered for this airframe, and that single number explains most of
the tuning problems below.

### Power system — resolved

First attempt tapped the ESC's battery rail through a buck converter to 5V 5A,
with a capacitor, fuse, and USB PD controller. Output was electrically noisy and
unreliable at high throttle.

Now on a Geekworm X1200 UPS HAT with dedicated 18650 cells. Independent power
means motor noise cannot reach the Pi, and the UPS gives clean shutdown
behaviour. It costs weight; worth it.

### Flight stack migration — done

Bring-up was on Betaflight to validate frame, motors, and basic flight. Once
manual flight was stable the project moved to ArduPilot, which supports
autonomous modes and external attitude commands that Betaflight does not.

## Simulation

Gazebo Harmonic + ArduPilot SITL, set up outside this repo, with a model built
to match the real quad rather than a generic copter:

- **Same sensors:** IMUs and barometer only, no GPS, no compass, the real FC's
  EKF source settings. The sim drifts in GUIDED_NOGPS exactly like the real
  quad, because the camera is the only horizontal position reference.
  (A test-only option turns GPS back on so `GUIDED`/`takeoff` work.)
- **Same camera:** the sim camera uses the calibrated intrinsics
  (2304×1296, fx ≈ fy ≈ 1718, HFOV 67.7°) and adds the Pi's ~125 ms of
  capture-to-result delay.
- **Same code path:** every script takes `--sim`; `Platform.py` swaps the Pi
  camera and serial link for the Gazebo camera and SITL's MAVLink port. Nothing
  else changes.
- **Hands-off test flights:** a scripted "pilot" plays the transmitter (arms,
  climbs in ALT_HOLD, flips the GUIDED_NOGPS switch) using Gazebo's ground truth,
  so a mission can be tested without flying by hand.

## Engineering notes

The interesting part of this project has been diagnosing failures from flight
logs rather than guessing at them. The main ones:

**A 10 Hz rate-loop limit cycle, not "vibration."** The airframe shook on every
flight. Props were replaced; nothing changed, because it was never mechanical —
VIBE means sat at ~2 m/s² with no clipping. Reading the dataflash logs: gyro
±43 °/s at 10 Hz, D term 1.4× the P term, plant gain 198 °/s per unit output at
212° of lag → **loop gain 0.99**, i.e. a marginally stable loop. ArduPilot's
default gains are tuned for a vehicle that hovers near 50% throttle, not 11%.
Retuning dropped roll oscillation RMS **20.79 → 1.80 °/s** and pitch
**23.62 → 1.43 °/s**, with the 9.8 Hz spectral peak gone entirely.

**A crash caused by a throttle floor above hover thrust.** `MOT_THST_HOVER` was
0.3297 while real hover throttle was 0.108 at the time (0.147 now — the
airframe has since gained weight). ArduPilot floors *average* throttle
at `MOT_THST_HOVER × ATC_THR_MIX_MAX` = 0.165 to preserve attitude authority —
above hover, so the vehicle climbs no matter what you command. In AltHold with
the throttle stick on the bottom stop it climbed 1.3 → 8.0 m at 2.5 m/s. The
oscillation above is what kept the attitude controller busy enough to trigger
it. Both fixed.

**Attitude commands that the FC silently discarded.** Every `SET_ATTITUDE_TARGET`
was being thrown away before reaching the attitude controller. Cause, found by
reading the ArduPilot source at the exact tag this vehicle runs: the three
body-rate ignore bits in `type_mask` must be *all* set or *all* clear, and the
partial mask every tutorial shows hits an "ill-defined body rates" branch. Also:
the target quaternion's yaw is an **absolute** earth-frame heading, so `yaw=0`
means "point north," not "hold current heading."

**The FC lost a committed parameter write.** Twenty verified parameter edits
reverted between sessions with no reflash. `STAT_RUNTIME` went *backwards*
(31660 → 31257), which a firmware-written monotonic counter cannot do unless
parameter storage rolled back. Consequence for the workflow: on this board a
param write is unproven until you power-cycle and read it back, and every new
log gets its boot parameter dump diffed against the intended file before the
flight is analysed as a test of anything.

**The tag was invisible in daylight, and it was exposure.** One outdoor flight
decoded the tag **0 times in 569 frames** with it plainly in view. Auto-exposure
meters the scene average, grass sits at a textbook mid-grey, and the white paper
went off the top of the range — 55% of the tag at ≥250, no black border left, so
no quad for the detector to find. Fixed with highlight-priority AE and −2 EV;
clipping went from 1.9% of the frame to 0.03%.

**The FC's gyro is not a proxy for the camera's vibration environment.**
Rolling-shutter jello in the flight video — measured at 2.5 ripple cycles per
frame against the sensor's 17.8 ms readout — puts the camera's dominant
vibration at **~139 Hz**. The FC's own gyro in that band predicts 0.1 px of image
displacement; the video shows 20–100× that. The FC sits on a damped mount and the
camera is bolted rigidly to the frame. Low VIBE numbers say nothing about what
the camera sees. Fix is silicone O-ring mounting targeting a ~30–50 Hz mount
resonance.

**A wrong type annotation in pupil-apriltags.** `Detector.detect()` is
annotated as returning one `Detection`; it returns a **list** (empty when no
tag is in frame). Fixed upstream:
[pupil-labs/apriltags#80](https://github.com/pupil-labs/apriltags/pull/80)
(open, pending review).

**Loop delay, not gain, was the limiting factor on the centring controller.**
The vision loop runs at 5.6 fps, and tilt commands *acceleration*, so the
controller closes a double integrator through ~309 ms of dead time (exposure and
readout, 125 ms `detect()`, frame quantisation, MAVLink and FC response). At the
bench-tuned `KP_TILT = 8.0` that left ~12° of phase margin on a manoeuvre that
ends with the aircraft touching the ground. Halving it to 4.0 restores 30°;
raising the frame rate alone would only have reached 19°.

## Software

- **ArduPilot / ArduCopter 4.6.3** — flight controller firmware
- **Python 3.10+** on the Pi — perception, control, MAVLink bridge
- **pupil-apriltags** (`tag36h11`), **OpenCV**, **NumPy** — detection and pose
- **Picamera2** — camera control (exposure, AE constraint mode, autofocus)
- **pymavlink** — MAVLink2 to the flight controller
- **uv** — dependency management

### Repo structure

```
src/search_detect_land/   the package (installed by `uv sync`)
  settings.py           link, flight-mode names, tag size, camera hardware
                        (exposure/focus), recording. No vision or control.
  missions/             the new vision + control code (state machine)
    land_on_tag.py      the mission: FSM, MAVLink, owns the camera
  detect_landing_platform.py  AprilTag detector for the new mission
  viewer.py             camera window for the new mission (`q` quits)
  control.py            centring/descent controller (placeholder)
  old_missions/         the original pipeline, kept runnable for comparison.
                        Watch/Bench tools still use its detector + controller.
    LandOnAprilTag.py   the full pipeline: detect → pose → de-rotate → command →
                        descend → hand off to LAND. Holds the old gains/gates.
    CenterOnAprilTag.py holds altitude and only centres. Never descends.
    SpinOnGuided.py     minimal GUIDED_NOGPS proof-of-acceptance test.
  camera/               frame sources, picked by Platform.py
    pi.py               Pi Camera Module 3 (calibration, undistort, exposure)
    sim.py              Gazebo camera sensor, same interface (--sim)
  Platform.py           real quad vs simulator: camera + FC link
  tools/                ground tools: bench checks, calibration, watching, FC logs
    WatchAprilTag.py    passive. SENDS NOTHING — safe in any flight mode. Records
                        what the camera saw during a manual flight.
    BenchDryRun.py      runs the real controller against the live camera and
                        sends nothing to the FC. Live gain/sign tuning, props on.
    BenchTiltProbe.py   powered, single-axis, gentle. Confirms translation signs
                        that a dry run cannot.
    CalibrateCamera.py  chessboard generation → capture → solve → verify.
    FetchFcLogs.py      pulls and summarises the FC's own dataflash .BIN logs
  comms.py              shared MAVLink: Pi→FC round-trip check, ground gate,
                        message intervals. The pre-flight self-test every
                        commanding script runs.
  config.py             flight.toml loading, validation, and profiles.
  flight_log.py         per-run .log + .csv
  flight_video.py       annotated video recording
  TESTING_CHECKLIST.md  what has been verified, how, and what is still assumed
  testing/              early prototypes, kept for reference
docs/                   design notes and reasoning behind the code (see below)
resources/calibration/  intrinsics, capture set, calibration record
resources/params/       ArduPilot parameter sets
logs/                   flight logs — Pi-side CSV/log/MP4 and FC-side .BIN
```

### Docs

The code keeps comments short; the reasoning, measurements and history behind
the values live in `docs/`:

- [docs/camera.md](docs/camera.md): resolution, exposure, motion blur, clipping, focus
- [docs/configuration.md](docs/configuration.md): `flight.toml` format, profiles, what isn't overridable
- [docs/simulation.md](docs/simulation.md): what `--sim` changes, the sim camera
- [docs/old_missions.md](docs/old_missions.md): safety model, attitude-command pitfalls, controller tuning, landing hand-off
- [docs/tools.md](docs/tools.md): WatchAprilTag troubleshooting, bench procedure, calibration, FC logs

### Configuration

Tuned values live in `flight.toml` at the project root, not in the flight
script. Both bench tools write it (press `c`); every script reads it at startup.
The field workflow is **tune → press `c` → fly**, with no editing of flight code
next to a live quad.

The constants in code (`settings.py`, `LandOnAprilTag.py`) remain the defaults —
`flight.toml` only overrides a whitelist on top, so no file means exactly the
default behaviour and deleting it is the revert. Some values are deliberately
*not* overridable (`TYPE_MASK`, the landing gates, `CAM_RES`) because they are
decisions with reasoning attached, or would silently invalidate the calibration.
A malformed or out-of-range config is refused before the camera is opened, and
each run's log records which settings differed from the defaults — so a log
always says exactly what flew.

## Milestones

- [x] Stable manual flight on Betaflight (initial bring-up)
- [x] AprilTag detection running on Pi 5 standalone
- [x] MAVLink2 over UART6, telemetry working
- [x] CV-triggered arming on the bench
- [x] Camera calibration (RMS 0.56 px, 27/30 views, HFOV ≈ 68°)
- [x] Position estimation from AprilTag pose (Pi-side)
- [x] ArduPilot migration + GUIDED_NOGPS attitude control confirmed in flight
- [x] Rate-loop retune — 10 Hz limit cycle eliminated, verified log-to-log
- [x] Attitude de-rotation of the tag sighting *(implemented, not yet flown)*
- [ ] Closed-loop centring over a stationary tag *(flown once, retuned, re-fly pending)*
- [x] Simulator matched to the real quad (sensors, camera intrinsics, delay)
- [x] Rewrite: FSM structure, wait-for-GUIDED_NOGPS and search states, camera window
- [ ] Rewrite: centre, descend and land states
- [ ] Autonomous landing on a stationary tag
- [ ] Jetson Orin Nano migration + CUDA acceleration
- [ ] Moving target / chase

## Running it

```bash
uv sync                          # also installs this package (editable)
source .venv/bin/activate
cd src/search_detect_land

# Passive — safe in any flight mode, sends nothing to the FC.
python3 tools/WatchAprilTag.py

# Bench tuning — real controller, live camera, nothing sent to the FC.
python3 tools/BenchDryRun.py          # needs a display; press c to save flight.toml

# Camera calibration
python3 tools/CalibrateCamera.py board    # print the chessboard at 100% scale
python3 tools/CalibrateCamera.py all      # capture ~20 views and solve
python3 tools/CalibrateCamera.py verify

# The new mission (in progress). Add --sim to run it against the simulator.
python3 missions/land_on_tag.py

# Commands the vehicle. Read TESTING_CHECKLIST.md first.
python3 old_missions/CenterOnAprilTag.py     # holds altitude, only centres
python3 old_missions/LandOnAprilTag.py       # the full thing
```

Anything that commands the vehicle self-tests on startup — it round-trips a
parameter read to prove the Pi→FC direction works (receiving telemetry only ever
proved FC→Pi, and that is the half that fails silently), and warns if control
starts while the FC still reports `ON_GROUND`.
