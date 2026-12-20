# Tools

Ground tools in `src/search_detect_land/tools/`. Each script's `--help` lists
its flags.

| Tool | Commands the FC? | Use it to |
|---|---|---|
| `WatchAprilTag.py` | no | see what the camera sees while you fly manually |
| `BenchDryRun.py` | no | check detection, the yaw sign, and tune gains live |
| `BenchTiltProbe.py` | **yes** (gently, one axis) | confirm the roll/pitch/yaw signs |
| `CalibrateCamera.py` | no | make `resources/calibration/*.pkl` |
| `FetchFcLogs.py` | no (log download only) | pull and summarise the FC's `.BIN` logs |

WatchAprilTag and the two Bench tools use the detector and controller from
`old_missions/LandOnAprilTag.py`. The bench tools save tuned values to
`flight.toml` with `c` (see [configuration.md](configuration.md)).

## WatchAprilTag: tag in frame but not decoding

"It isn't detecting the tag" is really several questions: at all? on the
ground? in the air? up to what altitude? and what does the frame look like
when it stops? WatchAprilTag answers them with no control authority. Hand-fly
over the tag in STABILIZE and read the recording and summary afterwards.

Three different camera faults look the same from the console. The overlay
shows exposure, gain, clipped-pixel % and focus figure-of-merit on every frame:

| Overlay shows | Fault | Try |
|---|---|---|
| `clip=` even 1–2% | **Blown out**: the white tag saturated and lost its black border | `--ev -2` |
| `exp=` high (>10000 µs) | **Motion blur** | `--manual-exposure-us 4000 --gain 6` |
| `exp=` low but still blurry | **Autofocus hunting** | `--fixed-focus 0` (infinity) |

Clipping fools you because the frame looks bright and healthy. clip% is over
the whole frame, and a tag at altitude is a small part of it: on 2026-07-30
the frame read 1.9% while the tag itself was 55% clipped, and a 57 s run
decoded the tag zero times with it plainly in view.

Smear (`smear_px = fx × tilt rate × exposure`) is shown against the size of
one tag cell (tag36h11 is 8 cells across including the border), since 3 px is
harmless on a tag filling the frame and fatal on one at 8 m. More than 1/3 of
a cell is flagged as blurred. That threshold is a rule of thumb, not a
measured limit.

At exit it logs an exposure diagnosis: whether the shutter cap was
enforceable, whether the shutter was under `BLUR_CEILING_US`, clipping, smear
statistics, and gain headroom. The gain-headroom estimate only holds for the
light that run saw: daylight is 7–10 stops brighter than a room.

Whatever works goes into `settings.py` or a `flight.toml` profile. See
[camera.md](camera.md).

## BenchDryRun / BenchTiltProbe

1. **BenchDryRun** (sends nothing): check the tag is detected reliably and
   the x/y/z and yaw ranges look sane. Rotate the tag and check `yawRate`
   reduces `yawErr` (`y` flips `INVERT_YAW`). Move the tag to a realistic
   offset and check roll/pitch aren't pinned at the clamp (too hot) or barely
   moving (too soft). To measure `SETPOINT_X_M`/`SETPOINT_Y_M`, hold the quad
   level and centred over the tag and read x/y.
2. **Roll/pitch signs need motion.** Either slide the airframe (held level)
   over the tag in BenchDryRun and check the commanded tilt points toward the
   tag (this is how the current signs were set; see
   [old_missions.md](old_missions.md)), or use **BenchTiltProbe**, which
   commands small single-axis tilts. Tethered or hand-held, low, over
   something soft.
3. Props off on the ground the FC ignores attitude commands entirely (ground
   handling). "No tilt" then means "you're on the ground", not "wrong sign".
4. Any probe run from before 2026-07-27 was talking to an FC that discarded
   every command (the `type_mask` bug), so its sign results are meaningless.

## CalibrateCamera

Writes `cameraMatrix.pkl` (3×3 K) and `dist.pkl` (distortion coefficients),
plus a JSON sidecar; old files go to `backup/<timestamp>/`. fx/fy/cx/cy become
the `camera_params` handed to pupil_apriltags. A bad calibration doesn't stop
detection: it quietly biases every pose, and with it the centring loop and the
altitude gates.

- **Calibrate at exactly the resolution the detector uses.** The script reads
  `CAM_RES`/`SENSOR_MODE` from `settings.py` and uses the flight camera setup,
  so this is automatic, but rerun it whenever those change.
- **Print the board at 100%** (no fit-to-page) and tape it flat to something
  rigid. Any bow ruins the result. The square size only affects reported board
  poses, not the saved intrinsics, so slight printer scaling is harmless.
- **How you move the board makes or breaks it.** Fill every part of the frame,
  at several distances, and tilt it 30–45° in different directions. Tilt is
  what separates focal length from distance; head-on shots give a confident,
  wrong answer. Distortion is only constrained where the board has been, and
  it's largest at the edges. Keep going until the 3×3 coverage grid and
  near/mid/far counters have no zeros.
- **Autofocus:** moving the lens changes the focal length slightly. Flight
  uses continuous AF, so calibrating over a range of distances averages over
  the focus travel, which matches flight. If you lock focus for flight
  (`AF_MODE = 0`), calibrate with the same lock: `--lens-position 0.0`.
- After solving it checks RMS (< 1 px), fx ≈ fy (within 5%), the principal
  point near centre, and ≥ 12 views. The FOV should match the lens (~66°
  standard, ~102° wide).
- `verify`: straight edges that bow in the raw view must come out straight
  in the undistorted view, especially near the edges.

## FetchFcLogs: what to look for

The FC's `ATT` message logs desired vs achieved attitude (`DesRoll`/`Roll`,
`DesPitch`/`Pitch`, `DesYaw`/`Yaw`). If attitude commands are accepted,
`Des*` follows what the Pi asked for (compare the Pi CSV's `cmd_*` columns).
If `Des*` sits at zero or just follows the sticks while the Pi log shows
commands going out, the FC is discarding them.

`CTUN` answers altitude questions: `DCRt` (desired climb rate) vs `CRt`
(actual), `DAlt`/`Alt`, and `ThO` (throttle out). If `DCRt` is ~0 through a
mode change and the quad still rose, the step came from the altitude
controller taking over, not from a commanded climb.

Speed: downloading over MAVLink at 115200 baud nets ~5–8 KB/s. `list` shows
sizes and estimates first. Raising the link's `SERIALn_BAUD` helps if you
download often.
