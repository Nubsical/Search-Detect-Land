# Old missions: design notes

Background for `src/search_detect_land/old_missions/` (LandOnAprilTag,
CenterOnAprilTag, SpinOnGuided): what was measured, and why the constants
have the values they do. The README's "Engineering notes" section has the
short versions of the bigger findings.

## Safety model (all three scripts)

- The RC 3-position switch on channel 6 sets the FC's flight mode directly
  (`FLTMODE_CH=6`): up = GUIDED_NOGPS, down/middle = STABILIZE.
- GUIDED_NOGPS is the only Copter mode that accepts `SET_ATTITUDE_TARGET`.
  Flip the switch down and the FC ignores everything the script sends: the
  switch, not the script, is the real safety gate.
- On top of that, each script **won't act until it has seen a mode other than
  GUIDED_NOGPS since it started** (the `armed` latch). A script that restarts
  while the switch is already up can't silently take control; it needs a
  deliberate flick down then up.
- **Bench-test props off first.** The sign conventions depend on how the
  camera is mounted.

## Sending attitude commands

### `TYPE_MASK` must be 0

The first version of SpinOnGuided used `type_mask = 1 | 2` ("ignore roll and
pitch rate, honour yaw rate"), as most tutorials show. ArduPilot rejects that.
From `ArduCopter/GCS_Mavlink.cpp` at Copter-4.6.3:

```cpp
if (!roll_rate_ignore && !pitch_rate_ignore && !yaw_rate_ignore) {
    ang_vel_body.x = packet.body_roll_rate; ...
} else if (!(roll_rate_ignore && pitch_rate_ignore && yaw_rate_ignore)) {
    // The body rates are ill-defined
    copter.mode_guided.init(true);
    return;
}
```

The three body-rate ignore bits must be all set or all clear. A partial mask
is discarded before it reaches the attitude controller, and each discarded
message also re-initialises guided mode: the old script was resetting guided
mode 10 times a second. Every command sent before the fix was thrown away.

The fix: send everything (quaternion, all three body rates with roll/pitch =
0, thrust), so `TYPE_MASK = 0`. Confirmed in flight 2026-07-27 with
SpinOnGuided. With mask 0 there's no partial acceptance, so a response proves
every field reaches the attitude controller.

### The quaternion's yaw is an absolute heading

`target_yaw_deg` is an earth-frame heading (0 = north), not a correction. It
used to be hard-coded to 0, which commanded a swing to north on every message
(hidden at the time because the mask bug discarded everything). Now the
target is the measured heading plus this cycle's turn. That stops it running
away if the quad can't keep up, and the yaw rate rides along as feed-forward.
Nothing is sent until the first ATTITUDE message gives a heading.

### Thrust is a climb rate

With `GUID_OPTIONS = 0` (confirmed from this vehicle's dataflash log), thrust
is a climb-rate command: 0.5 = hold altitude. With `WPNAV_SPEED_DN = 150 cm/s`,
`DESCEND_THRUST = 0.42` is (0.5 − 0.42) × 2 × 150 = **24 cm/s** of descent.
If the "thrust as thrust" bit (bit 3) is ever set, revisit both values;
`comms.check_tx_path` logs it at startup.

## If attitude commands still do nothing

In order of what to check:

1. **Nothing reaches the FC** (TX wire, wrong port, `SERIALn_PROTOCOL` not
   MAVLink). Incoming telemetry proves only FC → Pi. `comms.check_tx_path`
   round-trips a parameter read and refuses to continue without a reply.
2. **On the ground.** While ArduPilot thinks it's landed and the commanded
   climb rate isn't positive, it runs ground handling instead of the attitude
   controller. So a props-off bench test at thrust 0.5 accepts every command
   and moves nothing. `comms.GroundGate` warns about this.
3. **`GUID_OPTIONS` "thrust as thrust" bit** changes what thrust means.
4. **`GUID_TIMEOUT`** (3 s): if commands stop for that long the FC levels and
   zeroes the climb rate. `SEND_HZ = 10` is far inside it.

A small climb when switching into GUIDED_NOGPS is expected: the FC's altitude
controller takes over from your stick at its own estimate of hover.

The Pi deliberately doesn't send a HEARTBEAT (`SEND_HEARTBEAT = False`).
ArduPilot doesn't need one, and with `FS_GCS_ENABLE` on it would make the
script's death trigger the GCS failsafe.

## Horizontal controller (tag offset → tilt)

`pose_t` from pupil_apriltags is `[x, y, z]` in the camera frame: x = image
right, y = image down, z ≈ altitude. A PD controller drives x and y to zero.
Tilt commands acceleration, so it's a double integrator.

### Gains are limited by loop delay

The vision loop ran at 5.6 fps with `detect()` at ~125 ms, so a correction
reaches the FC about 309 ms after the image it's based on:

| | ms |
|---|---|
| exposure + readout | 20 |
| `detect()` | 125 |
| frame quantisation (half a period at 5.6 fps) | 89 |
| MAVLink + FC attitude response | 75 |
| **total** | **~309** |

At `KP_TILT = 8` the loop runs at ωn = 1.17 rad/s with ~33° phase margin
before delay, and the delay takes 21° of it: about 12° left (rule of thumb:
30°), unstable near 485 ms total delay.

| KP_TILT | Phase margin | Settling period |
|---|---|---|
| 8.0 | 12° | 5.4 s |
| **4.0** | **30°** | **7.6 s** |

A higher frame rate alone doesn't fix it (KP 8 at 11 fps is still only 19°).
Halving `detect()` (e.g. lower `CAM_RES`) buys margin you can then spend on KP.
These are linearised estimates (a = g·θ, assumed 75 ms FC response, inner loop
ignored); check DesRoll vs Roll in the dataflash ATT messages.

### Sign conventions

Measured 2026-08-08 with BenchDryRun by **sliding** the airframe, held level,
over a fixed tag:

- quad slid right → tag left of centre → needs −roll, was reading + → `INVERT_ROLL = True`
- quad slid behind → tag ahead → needs −pitch, was reading + → `INVERT_PITCH = True`
- roll answered to left/right and pitch to fore/aft → `SWAP_XY = False`

Uninverted, the quad would have tilted away from the tag and diverged.

Calibrate by translating, never by tilting: pitching nose-up swings the camera
forward, so the tag moves the opposite way in the image and you'd set the
flags backwards.

### De-rotation

The camera tilts with the airframe. A quad exactly over the tag but pitched
5° nose-up at 3 m sees the tag 26 cm behind centre. Uncorrected:

- **Positive feedback.** Nose-up swings the camera forward, the tag appears
  aft, which reads as "I'm ahead of the tag" and commands more nose-up. Loop
  gain is KP_TILT·z, so it grows with altitude: ~0.2 at 3 m, ~0.7 at 10 m,
  self-exciting near 14 m at KP_TILT = 4.
- **The descent gate stops firing.** "Centred" becomes a levelness
  requirement (within 1.5° at 3 m, 0.9° at 5 m), so in wind it hovers and
  never descends.

`derotate()` adds z·tan(tilt) per axis using the FC's measured attitude. The
sign comes from `INVERT_ROLL`/`INVERT_PITCH`, which encode the same mounting
fact (camera-x points to body-left, camera-y to body-front). Past
`DEROTATE_MAX_TILT_DEG` the correction is skipped because tan() blows up.

### Camera lever arm (`SETPOINT_X_M`, `SETPOINT_Y_M`)

Zeroing the tag's camera-frame offset parks the *camera* over the tag. If the
camera is off-centre, the setpoints move the target so the *quad centre* ends
up there. Since `pose_t` is in metres, it's a fixed offset at all altitudes.
To measure: hold the quad level with its centre over the tag, run
BenchDryRun, and copy the x and y it prints.

## Yaw

The tag's yaw from `pose_R` is driven to zero so the quad faces the tag's
front.

`MAX_YAW_RATE_DEGS` was cut 45 → 25 on 2026-08-10 after the first real
centring flight (`logs/CenterOnAprilTag_20260810_142759`, GUIDED t = 192–248 s).
The tag was ~88° off the quad's heading, so yaw sat at the 45°/s clamp for all
93 frames. Yawing that fast sweeps the tag across the frame, and the tilt loop
chased the sweep: x went +0.07 → +0.60 m, y +0.19 → +0.54 m, never centred.
The airframe can yaw at 45°/s (SpinOnGuided proved it); it's just too fast
while holding position from the same camera. Also lay the tag down roughly
nose-aligned so the yaw error starts under ~30°.

## Detector

- `QUAD_DECIMATE = 1.0`: decimation is the biggest speed knob and the biggest
  range killer. Left at 1.0 for maximum altitude.
- `QUAD_SIGMA = 0.5`: a little blur helps decode small, distant tags. 0.8 was
  chosen for the noisier NoIR camera; the IR-cut module is cleaner, so start
  around 0.4–0.5 and tune with BenchDryRun.
- `NTHREADS = 4`: the Pi 5's core count; try 3 if the main loop starves.

## Landing hand-off

Land keeps centring and descending under vision as long as it can see the tag.
The tag disappears when the quad is low enough that it overflows the frame,
and that is the cue to let the FC's LAND mode finish:

- `COMMIT_ALT_M = 0.5`: tag lost with last z ≤ this, while centred, for
- `COMMIT_LOST_S = 0.4`: at least this long (so one dropped frame doesn't
  trigger it) → switch to LAND.
- `MIN_TRACK_ALT_M = 0.2`: still visible but this low and centred → LAND.

A tag lost while high or off-centre is treated as a dropout: hover level,
hold heading, wait for the pilot. There's no GPS or optical flow, so nothing
else knows where the quad is; it never descends blind.
