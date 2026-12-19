# LandOnAprilTag — testing & tuning checklist

Everything to verify/tune before trusting `LandOnAprilTag.py` to center over an
AprilTag and land on it. Tools referenced:

- **`BenchDryRun.py`** — sends NOTHING to the FC (100% safe). Live overlay of the
  real controller's output; toggle sign flags and tune gains live.
- **`BenchTiltProbe.py`** — POWERED, gentle, single-axis. Confirms the one thing a
  dry run can't: roll/pitch translation direction vs. camera mount.

**Tuned values now live in `flight.toml`** (project root), not in the flight
script. Both bench tools write it with `c`; every script reads it on startup.
So the field workflow is *tune → press `c` → fly*, with no editing of flight
code next to a live quad. Details:

- The constants in `LandOnAprilTag.py` are still the **defaults and the
  documentation** — all the reasoning stays there. `flight.toml` only overrides
  a whitelist on top. **No file = exactly the old behaviour**, and deleting it
  is the revert.
- `--profile NAME` applies a `[profile.NAME]` section over the base, which is
  how an indoor bench setup and an outdoor flight stop overwriting each other
  (the exposure difference between them is ~5 stops — see §9).
- `--no-config` ignores the file; `--config PATH` points somewhere else.
- **Not overridable on purpose:** `TYPE_MASK`, `SEND_HZ`, `HOVER_THRUST`,
  `DESCEND_THRUST`, the `COMMIT_*`/`MIN_TRACK_*` landing gates, and
  `CAM_RES`/`SENSOR_MODE`. Those are decisions with reasoning attached (or, for
  the last two, would silently invalidate the calibration), not knobs. A bad or
  out-of-range file is **refused, not flown** — every script exits before
  opening the camera.
- Each run's log records which settings differed from the defaults, so a log
  still tells you exactly what flew.

Same safety gate as `SpinOnGuided.py` everywhere: commands only apply in
`GUIDED_NOGPS` (channel-6 switch UP); flip DOWN → STABILIZE → instant manual
control. The `armed` latch also refuses to act until it has seen a
non-GUIDED_NOGPS mode once since the process started.

> *Note, so this doesn't get re-flagged from the logs:* channel 6 sits at 982 µs
> for the whole of logs 76 / 79 / 80 / 81 simply because those were Stabilize and
> AltHold test flights — the switch was never thrown. The mapping is fine:
> `FLTMODE_CH = 6`, `FLTMODE1–4 = STABILIZE`, `FLTMODE5/6 = GUIDED_NOGPS (20)`,
> so C6 ≥ 1621 µs selects GUIDED_NOGPS. Channel 7 (`RC7_OPTION = 70`, AltHold) is
> a separate aux-function switch and is *not* the escape — don't confuse the two.

> **Anything you "verified" with `BenchTiltProbe.py` before the `TYPE_MASK` fix
> must be re-done.** Every `SET_ATTITUDE_TARGET` these scripts sent was being
> discarded by the FC (partial body-rate ignore mask — see the note on
> `TYPE_MASK` in `LandOnAprilTag.py`), so the probe never actually moved the
> vehicle and §2 below could not have told you anything. Sign conventions are
> still UNCONFIRMED.
>
> The fix itself is now **confirmed in flight (2026-07-27, §0)**, so a re-run
> of §2 will finally measure something real.

**Every script that commands the FC now self-tests on startup** (`SpinOnGuided`,
`LandOnAprilTag`, `CenterOnAprilTag`, `BenchTiltProbe`), via the shared
`FlightComms.py`:

- **Pi → FC round-trip.** It reads a parameter back before doing anything else.
  No reply → it refuses to run. Receiving telemetry only ever proved FC → Pi;
  this is the half that was never checked, and the half that fails silently.
- **Ground gate.** It streams `EXTENDED_SYS_STATE` and warns when control starts
  while the FC reports `ON_GROUND`, then announces the `IN_AIR` transition. On
  the ground ArduPilot runs ground handling instead of the attitude controller,
  so a props-off run accepts every command and moves nothing — which looks
  exactly like the bug we just spent a flight diagnosing. The `landed` and
  `fc_armed` CSV columns are now populated by all four scripts.

---

> ## GATE — mostly CLEARED *(updated 2026-08-10; supersedes the 2026-08-02 gate)*
>
> The 2026-08-02 version of this gate is obsolete. `e291d61` flew the 08-07
> retune and validated it, so items 2–4 below are **done, not pending**:
>
> - [x] **Airframe inspected** — 2026-08-10, reported fine.
> - [x] **Retune validated IN FLIGHT.** Log 82 → 83, both Stabilize hover:
>       roll 5–15 Hz RMS 20.79 → **1.80** °/s, pitch 23.62 → **1.43** °/s,
>       9.8 Hz peak @ 18.5 → **no peak**. That commit also establishes the
>       residual camera wobble is NOT the control loop — 90% of what the camera
>       sees is below 1.5 Hz, where commanded rate matches measured, i.e. stick
>       input and position drift in Stabilize with no position reference.
> - [x] **`MOT_THST_HOVER` measured and written** = 0.147, from log 82 `CTUN.ThO`
>       (sd 0.0022, 573 samples under 20 cm/s climb). No AltHold relearn needed;
>       `MOT_HOVER_LEARN = 2` will still refine it on its own.
> - [ ] ~~AUTOTUNE~~ — **not required.** The retune eliminated the limit cycle and
>       the residual is not the controller. AUTOTUNE is an aggressive manoeuvre
>       and buys tracking crispness this project does not currently need; a
>       gentle 2 m centring test does not depend on it. Revisit only if flight
>       shows the FC lagging commanded angles (`ATT`: `DesRoll` vs `Roll`), which
>       would also invalidate the 75 ms FC-response assumption behind §4's
>       phase-margin numbers.
>
> ### ⛔ What DOES still block flying: IMU1
>
> From `e291d61`, unresolved: **IMU1's accelerometer is bad and
> temperature-dependent.** Measured against gravity while stationary, IMU0 is
> −0.10% at 36 °C and −2.60% at 64 °C; IMU1 is +1.90% at 36 °C and **+11.51% at
> 66 °C**. This blocked arming outright in log 85 — nine "Accels inconsistent"
> rejections, zero flights.
>
> The board self-heats ~30 °C above ambient at +5–6 °C/min while idling on the
> ground, and cools ~14 C in flight from prop wash. **So the trigger is ground
> idle in warm weather, not flight.** Practical mitigation for a test session:
> power up and arm promptly, do not leave it sitting armed-and-idle while you
> set up the tag and the Pi. `INS_TCAL1/2_ENABLE` are both 0, so temperature
> calibration is the real fix. `EK3_IMU_MASK = 3` currently runs an EKF3 core on
> the bad IMU; no lane switch occurred in 83 or 84.
>
> Also unexplained, from log 84 t=329.10: a −307 °/s roll spike with +28 °/s
> commanded during a 1.4 m/s descent, recovered in 0.4 s, descent stopping dead
> at 1.35 m at that instant. Possibly ground or object contact.
>
> **Run `WatchAprilTag.py` during every flight from here**, with a tag under the
> hover. It sends nothing, so it is safe in any mode. With the FC powered it
> fills in `tilt_dps` and `smear_px` — the last unmeasured perception numbers —
> against REAL flight rates rather than dataflash estimates, and gives the first
> in-flight detection rate under actual motion rather than a hand-held bench
> figure. Zero added risk, closes two open items for free.

---

## 0. Confirm commands are being accepted at all  ✅ *2026-07-26*
- [x] Run `SpinOnGuided.py`. Its startup round-trips a parameter read, which is the only proof the **Pi → FC** direction works (receiving telemetry only proves FC → Pi).
- [x] Airborne, flip to GUIDED_NOGPS and check its status line: `meas=` should track `cmd=`. If `sent` climbs while `meas` stays ~0, commands are still being rejected — fix that before anything below.
      *(Observed: it spins. Because `TYPE_MASK = 0` there is no partial-acceptance path — the FC takes or discards the whole `SET_ATTITUDE_TARGET`, so an observed yaw response proves the quaternion, all three body rates AND thrust are reaching the attitude controller. The 2292c70 fix is confirmed against the vehicle.)*
      **Proves acceptance only.** It says nothing about the roll/pitch sign conventions (§2, still unconfirmed) or whether `HOVER_THRUST = 0.5` is actually neutral (§5).
- [x] Note: nothing will spin on the ground. At `HOVER_THRUST = 0.5` (zero climb rate) the FC runs ground handling instead of the attitude controller while it still believes it is landed. *(Now detected and announced automatically — the scripts warn on `ON_GROUND` at the moment control starts, so this can never again be mistaken for a rejection bug.)*

---

## 1. Camera calibration — `CalibrateCamera.py`  ✅ *done 2026-07-26*
- [x] `python tools/CalibrateCamera.py board` → print `resources/calibration/chessboard.svg` at **100% / actual size**, tape it FLAT to something rigid, measure a square. *(9×6 inner corners, 14.14 mm square)*
- [x] `python tools/CalibrateCamera.py all` → capture ~20 views (fill the frame EDGES, vary DISTANCE, TILT ~30–45°) then solve. It reads `CAM_RES`/`SENSOR_MODE` from `LandOnAprilTag.py`, so the result matches flight by construction. *(27 of 30 views solved, at 2304×1296 == `CAM_RES`)*
- [x] Check the printed sanity block: RMS < 1.0 px, fx≈fy, cx/cy near frame centre, FOV plausible. *(RMS 0.56 px; fx 1718.1 / fy 1715.9 = 0.13% apart; cx 1143 vs 1152, cy 626 vs 648; HFOV ≈ 68° — matches a standard IMX708.)*
- [x] `python tools/CalibrateCamera.py verify` → straight edges must come out straight, especially at the frame edges.
- [ ] If you change `CAM_RES`, recalibrate to match (intrinsics are in pixels).

  Result lives in `resources/calibration/{cameraMatrix,dist}.pkl`, with the full
  record (views used, board geometry, RMS) in `calibration_info.json`. Previous
  intrinsics backed up to `resources/calibration/backup/20260726-183833/`.
- Why it matters: pose accuracy drives BOTH horizontal centering AND the
  altitude gates for the LAND hand-off (`COMMIT_ALT_M` / `MIN_TRACK_ALT_M`).
- [ ] **Sanity-check reported `z` against a tape measure** — deferred 2026-08-10,
      not dismissed. In the 1.5 m baseline run the camera reported z = 1.50–1.55 m
      while the height was believed to be ~2 m. Almost certainly the estimate
      rather than the pose (`TAG_SIZE` is caliper-verified at 0.125, and z was
      steady to ±1.1 cm), but it is untested either way. It matters because every
      landing gate is fed by this same `z`: if it reads 1.53 when the truth is
      2.0, `COMMIT_ALT_M` and `MIN_TRACK_ALT_M` both fire at the wrong height.
      One minute with a tape settles it.

## 2. Roll/pitch translation signs — `BenchDryRun.py` (mapping) → `BenchTiltProbe.py` (powered)
- [x] **Camera→command mapping measured 2026-08-08** with `BenchDryRun`, by sliding the airframe (held LEVEL) over a fixed tag — translation, not tilt. Both axes were backwards on both sides:

      | moved | tag ends up | needs | read (pre-flip) |
      |---|---|---|---|
      | quad RIGHT | left of centre | −roll | **+** |
      | quad BEHIND | ahead | −pitch | **+** |

      → `INVERT_ROLL = True`, `INVERT_PITCH = True`, `SWAP_XY = False`. All four directions re-verified as driving TOWARD the tag.
      **Both axes inverted with no swap is the signature of a camera mounted rotated 180°** (a half-turn flips both image axes and swaps neither) — coherent as a single mounting fact rather than two coincidences. Check the ribbon points at the tail.
- [x] Note whether `SWAP_XY` was needed. *(Not needed — roll answered to left/right and pitch to fore/aft, so the camera is aligned to the airframe axes, just rotated within them.)*
- [ ] **Powered confirmation still open** — `BenchTiltProbe.py`, tethered, low, over a soft surface, once the gate clears. The dry run proves the tag's image position maps to the right *commanded* direction; it cannot prove the FC and airframe then translate the way ArduPilot's conventions say they will.
- [ ] **Do NOT re-derive these by tilting the airframe.** Rotation moves the tag in the image the OPPOSITE way to translation — pitching nose-up rotates the belly, and the camera with it, FORWARD, so the tag lands *behind* image centre. Calibrating from a tilt sets both flags backwards. (`BenchDryRun` has no MAVLink, so de-rotation is inactive there and this stays true of the bench test regardless of §14.)

## 14. Attitude de-rotation  ✅ *implemented 2026-08-08, UNFLOWN*
The controller used to read the tag's camera-frame offset as "the quad is displaced from the tag", which only holds while the quad is level. Tilting swings where the camera looks, so a quad sitting exactly over the tag but pitched 5° at 3 m saw a 26 cm offset that did not exist. `derotate()` now subtracts `z·tan(tilt)` per axis before the P term, D term and `centred` gate read it, using `meas_roll`/`meas_pitch` the scripts already had.
- [x] Kills the **positive feedback**: nose-up made the tag land aft of centre, which read as "I am ahead" and commanded more nose-up. Loop gain `KP_TILT × z` — 0.2 at 3 m, 0.7 at 10 m, unity near **14 m**, which capped the search altitude. Simulated at 10 m, a 5° roll disturbance commanded +3.50° of roll before, 0.00° after.
- [x] Unblocks the **descent gate**: `centred` needs both offsets under `CENTRE_TOL_M`, so phantom offset silently made it a levelness requirement — within 1.5° at 3 m, 0.9° at 5 m. In wind the quad would hover over the tag, correctly positioned, refusing to descend. `centred` now flips 0 → 1 for a tilted-but-centred quad.
- [x] A genuine 0.5 m offset still reads +2.00 identically whether level or rolled 5°, so real corrections are not dulled.
- [ ] **VERIFY IN FLIGHT — simulation only so far.** Watch that `centred` stops flickering off every time the quad tilts, and that no new oscillation appears. `DEROTATE = False` is the one-line revert; every run's config block records which mode it flew in, so an A/B is two flights.
- [ ] **Known residual:** attitude is sampled when the frame is PROCESSED, not captured, so ~300 ms of loop delay leaves error during *fast* attitude changes. Steady state — the case that drove both problems — is fixed. Proper fix is timestamping the sighting and interpolating attitude to it.

## 3. Yaw sign — `BenchDryRun.py`
- [x] Rotate the tag under the camera → confirm `yawRate` shrinks `yawErr` toward 0. Flip `INVERT_YAW` (`y`) if it grows. *(2026-07-26: sign correct, `INVERT_YAW = False` kept. Proportional band verified — 33°→40 deg/s, 13°→17 deg/s, slope ≈1.15 vs `KP_YAW` 1.2. Clamps above 37.5° error as expected.)*
- [ ] Confirm which tag edge is the "front" = the heading you want at touchdown.

## 4. Gains — `BenchDryRun.py`, then careful flight
- [x] `KP_TILT` / `KD_TILT`: start soft. Watch for the `CLAMPED` flag (too hot) or sluggish response (too soft). *(2026-07-26 bench: defaults `KP_TILT = 8.0` / `KD_TILT = 4.0` kept. No `CLAMPED` at 0.5 m offset held steady; fast hand-waves peaked at 3.0 of 8.0. Static noise test — tag and camera both fixed — showed no measurable jitter, so KD is not amplifying pose noise.)*
- [x] **`KP_TILT` halved to 4.0 on delay grounds** *(2026-08-08)*. The bench test above only checked amplitude and noise — it could not see the loop's **phase margin**, which is what the update rate actually costs you. Tilt commands acceleration, so this closes a double integrator through ~309 ms of dead time (20 ms exposure+readout, 125 ms `detect()`, 89 ms frame quantisation at 5.6 fps, ~75 ms MAVLink + FC response):

      | | phase margin | ζ | overshoot | settling period |
      |---|---|---|---|---|
      | `KP_TILT` 8.0 | 12° | 0.29 | 38% | 5.4 s |
      | **`KP_TILT` 4.0** | **30°** | 0.41 | 24% | 7.6 s |

      Instability sits near 485 ms of total delay, so 8.0 was inside 1.6× margin on a manoeuvre that ends with the aircraft touching the ground. `MAX_TILT_DEG = 8.0` is unchanged and still reachable — the clamp now engages at a 2.0 m offset instead of 1.0 m, far outside the `CENTRE_TOL_M` regime.
      **These are linearised estimates** (`a = g·θ`, assumed 75 ms FC response, ArduPilot's inner loop ignored). Confirm from the dataflash `ATT` message: `DesRoll` vs `Roll` during a centring attempt shows the real ringing. Still oscillating → lower further; sluggish with no overshoot → room to raise.
- [x] `KP_YAW` — verified in §3. **`MAX_YAW_RATE_DEGS` partly settled**: §0 flew a sustained 45 deg/s yaw and the vehicle tracked it, so 45 is achievable — the airframe is not the limit. What is still untested is 45 deg/s *while centring*: rotating the camera swings the tag's x/y in frame, so the yaw loop and the tilt loop fight each other. Consider 25–30 for the first tag-tracking flight and raise once centring is stable. Not a bench call. Note there is no key binding to sweep this one live, but `c` *does* write it, so set it in `flight.toml` (or `LandOnAprilTag.py`) rather than expecting to tune it on the bench.
- [x] `MAX_TILT_DEG` (cap on commanded roll/pitch). *(8.0 kept; only reached during deliberate fast waves.)*
- [x] Press `c` to save the tuned config. *(No gains changed, so the defaults stand — nothing was written. As of the `flight.toml` change this writes the file the flight scripts read, instead of printing a block to paste into the flight script by hand.)*
- [ ] **Re-check these in flight after the retune.** They should still be the right starting point — the FC's *angle* loop (`ATC_ANG_RLL/PIT_P = 4.5`) was not touched, so a commanded 5° still produces 5°. What changed is the rate loop underneath it, which was adding ±0.6° of 10 Hz jitter on top of every commanded angle. Expect the same gains to feel *cleaner*, not different. If they now feel sluggish, that is the rate retune being conservative (loop gain 0.52) and is AUTOTUNE's job to fix, not `KP_TILT`'s.

## 5. Thrust / altitude  *(bench props-off → tethered)*
- [x] `HOVER_THRUST = 0.5` — **verify 0.5 actually holds altitude on your FC.** If the `GUID_OPTIONS` "thrust as thrust" bit is set, this mapping changes. *(Resolved: `GUID_OPTIONS = 0` confirmed from this vehicle's dataflash log, so the thrust field IS a climb rate and 0.5 = zero climb. `SpinOnGuided.py` also re-reads and prints it at startup. Scaling: `WPNAV_SPEED_UP` 250 / `WPNAV_SPEED_DN` 150 cm/s.)*
- [ ] Re-check the slight climb on switching to GUIDED_NOGPS. **Cause identified 2026-08-02 — it was almost certainly not the `TYPE_MASK` rejection spam.** `MOT_THST_HOVER` was `0.3297` while real hover throttle is `0.108`. Whenever the attitude controller is working hard, ArduPilot floors *average* throttle at `MOT_THST_HOVER × ATC_THR_MIX_MAX` = **0.165** to preserve roll/pitch/yaw authority — which is *above* hover, so the vehicle climbs regardless of what thrust you command. In flight 81 this pinned it climbing at 2.5 m/s for 1.7 s with the throttle stick on the bottom stop, and it is what crashed the vehicle. The 10 Hz rate-loop oscillation is what kept the attitude controller busy enough to trigger it. Both are now fixed — re-check whether any climb remains.
      *Same mechanism applies in GUIDED_NOGPS: `HOVER_THRUST = 0.5` means "zero climb rate", but the mixer floor overrides it, so a commanded zero climb still climbed.*
- [ ] `DESCEND_THRUST = 0.42` — tune for a gentle descent rate.
- [x] `COMMIT_ALT_M = 0.50` — if the tag is lost (centred) at/below this z, it's read as "too close to see" → hand off to `LAND`. Set it a bit ABOVE the altitude where your tag actually drops out of frame (measure that in `BenchDryRun.py` by lowering onto the tag).
      *(2026-07-26 bench: dropout measured at z = 0.18 while actively centred, vs 0.165 predicted from the vertical FOV (41.4°) — 9% agreement, so the geometry model holds. Extrapolating to the `CENTRE_TOL_M = 0.08` worst case: ~0.23 m if offset along the long axis, **~0.41 m along the short axis** (vertical FOV is the binding constraint). 0.50 sits ~9 cm above that worst case → **KEEP AS IS**. Note the centred-only 0.18 figure makes 0.50 look far too conservative; it isn't. Off-centre is the case that matters.)*
- [ ] **Confirm the ~0.41 m off-centre dropout by measurement** — it is extrapolated, not observed. Repeat the lowering test holding the tag ~8 cm off-centre along the SHORT frame axis.
- [ ] `MIN_TRACK_ALT_M = 0.20` → **raise to 0.25.** Hard floor: still-visible + centred at/below this z hands off anyway. At 0.20 it sits only 2 cm above the measured 0.18 centred dropout, so the tag usually vanishes before the gate can fire. 0.25 gives it room and stays well under `COMMIT_ALT_M`.
- [ ] `COMMIT_LOST_S = 0.4` — debounce so one dropped frame doesn't trigger `LAND`.

## 6. Tolerances
- [ ] `CENTRE_TOL_M = 0.08` and `YAW_TOL_DEG = 8.0`. Too tight → never commits to descending; too loose → lands off-center/off-heading.
- [ ] **Re-judge these only AFTER §14 has flown.** Until de-rotation, `CENTRE_TOL_M` was being consumed by phantom tilt offset rather than by real position error, so "it never commits to descending" had a cause that loosening the tolerance would have papered over — at the price of landing off-target. Now the 8 cm is spent on actual position error. If it still refuses to descend, that is a real tuning question.

## 7. Detector performance  *(Pi 5 / IMX708)*
- [x] Measure actual FPS at `2304×1296`. *(2026-08-08: **5.6 fps**, `detect()` 124–131 ms, consistent across six runs. Note `SEND_HZ = 10` is unreachable — the send sits inside the vision loop, so the command rate IS the frame rate.)*
- [x] If the control loop feels unstable from a low update rate: lower `CAM_RES` FIRST (still full FOV), only then raise `QUAD_DECIMATE` (it costs altitude). *(2026-08-08: addressed from the **gain** side instead — see §4. At 5.6 fps the loop carries ~309 ms of delay, which left `KP_TILT = 8` with ~12° of phase margin. Halving `KP_TILT` restores 30° for free; raising the frame rate alone would only have reached 19°, so the gain was the dominant term. Lowering `CAM_RES` is still the right move if you later want the settling time back — it buys margin that can then be spent on `KP_TILT`, in that order.)*
- [ ] Tune `QUAD_SIGMA` (default 0.5) for best long-range detection. Sweep 0.0 → 1.0 and watch which value decodes the most distant tag. *(Untested. Worth doing at high gain specifically — 0.5 was chosen for a clean image, and a dim-light flight runs much noisier.)*

## 8. Autofocus
- [ ] Confirm continuous AF (`AfMode=2`) keeps the tag sharp across altitudes without hunting-induced dropouts.
- [ ] If it hunts badly, fall back to manual focus at a compromise distance.

## 9. Lighting  *(IR-cut module — no IR illumination option)*
- [x] Bright sun: check the tag isn't overexposed/washed out (kills black/white contrast). **This was the whole bug.** *(2026-08-08: flight `CenterOnAprilTag_20260730_150651.mp4` decoded the tag **0 times in 569 frames** with it plainly in view. Cause: AE meters the scene average, grass sat at a textbook 140, and the white paper went off the top — 55% of the tag ≥250, darkest pixel on it 104, against grass at 114–166. No black border left, so no quad to find. Fixed with `AeConstraintMode = 1` (Highlight) + `EXPOSURE_VALUE = -2.0`. Clipping now 0.03% median vs 1.9% frame-wide before.)*
- [ ] Matte paper, not glossy — specular glare off a laser print destroys the quad edges. **Still unverified in direct sun**, and sun adds glare no indoor test reproduces. If clipping returns outdoors, go `--ev -3` before suspecting anything else.
- [x] Low light: short exposures may underexpose → accept more motion blur, or fly in better light. *(2026-08-08: quantified. Indoors AE runs 17.2 ms at gain 1.5; the gain ceiling of 16 means the shortest affordable indoor exposure is ~2.7 ms. Outdoors AE picks **0.96 ms at gain 1.12** unaided — 18× shorter — so daylight is not remotely light-limited.)*
- [x] Motion blur vs. exposure is the key trade while the quad is moving. *(2026-08-08: measured both ways. Indoors, where AE runs long, pinning 4 ms tripled the detection rate and lifted decode margin at matched range from 30.4 to 43.1 — blur genuinely dominates there. Outdoors it does not arise: 0.96 ms gives 1.44 px of smear at the p90 tilt rate of 50 °/s, against an 8.9 px tag cell at 3 m. **So `MANUAL_EXPOSURE_US` stays 0 — pinning an indoor-derived shutter outdoors would be ~5 stops over and would blow the tag out again.**)*
- [ ] **A dim-light flight puts you straight back in the blur regime.** `MAX_EXPOSURE_US` is inoperative — 8000 µs against this sensor mode's 17849 µs floor — so dusk/heavy overcast lets AE run to ~17.8 ms with nothing stopping it. `WatchAprilTag`'s summary now states whether the exposure actually used cleared `BLUR_CEILING_US`. Check it before any flight in poor light, and pin the shutter for that flight if it does not.
- [ ] **Re-measure in-flight blur after the retune.** The airframe was oscillating at 10 Hz, ±0.6°, continuously, for the whole of every flight logged so far — a peak angular rate of ±43 °/s. At 2304×1296 with a 68° HFOV (33.9 px/°) that is ≈**1460 px/s** of image motion:

      | exposure | smear |
      |---|---|
      | 1 ms | 1.5 px |
      | 2 ms | 2.9 px |
      | 4 ms | 5.8 px |
      | 8 ms | 11.7 px |
      | 16 ms | 23.3 px |

      Ceiling is ~41 px (the full 1.2° peak-to-peak excursion), since the motion reverses every 50 ms. So the tag was being smeared on *every* frame, in the hover, with the vehicle nominally holding still. The exposure cap added in `0b1e746` was treating the symptom — re-check whether it is still needed, or can be relaxed to buy back low-light performance (§9).

## 10. Physical tag
- [x] `TAG_SIZE = 0.125` must match the printed tag edge (metres). *(2026-07-26: measured with calipers, 0.125 confirmed.)*
- [ ] Detection altitude scales with physical tag size — **a bigger tag is the cheapest way to gain altitude.**

## 11. LAND handoff
- [ ] Confirm the FC has `LAND` mode and that entering it without GPS descends in place acceptably.
- [ ] After handoff this script stops commanding. Flipping channel-6 down then goes LAND → STABILIZE.

## 12. Tag-loss policy
- [ ] Loss while **high** (last z > `COMMIT_ALT_M`) or while **off-centre** → hovers level indefinitely, never blind-descends. Flip channel-6 down to take over.
- [ ] Loss while **low + centred** (last z ≤ `COMMIT_ALT_M`, held ≥ `COMMIT_LOST_S`) → interpreted as "on top of the tag" → hands off to `LAND`. **Verify on the bench that your tag really does drop out only when the quad is genuinely low**, so a mid-air dropout can't be mistaken for touchdown. A larger tag or higher `COMMIT_ALT_M` widens the margin.

## 13. Camera mounting orientation
- [ ] Axis mapping assumes the camera is roughly aligned with the airframe (`SWAP_XY` handles a 90° rotation). If mounted at an odd angle, that assumption breaks.

---

### Next session — the short list

The perception side is now measured rather than assumed *(2026-08-08)*. What is
left is all **behaviour under motion**, and none of it needs the gate cleared:

1. **`BenchDryRun.py`, props off, hand-held** — needs a display (`cv2.imshow` has
   no headless guard, unlike `WatchAprilTag`), so a monitor on the Pi or `ssh -X`.
   - [x] §2 sign conventions — **done 2026-08-08, both axes were inverted.**
   - [x] `KP_TILT` confirmed at 4.0 via the config dump.
   - [x] Regression check after pulling `f2d815c`/`99d0a4b` — **roll and pitch
         both read correct 2026-08-08.** Flags persisted; de-rotation correctly
         inactive here (no MAVLink), so behaviour matched the run that set them.
2. **Detection reliability at flight range** — the one perception gap left. Every
   logged run so far was at 0.8–1.1 m. Hold the tag steady at **2 m, 3 m, 4 m** and
   watch the detection rate and `decision_margin`. Dropouts here matter more than
   anything else on this list: with no GPS and no optical flow the camera is the
   **only** source of position, so a lost tag means fully open-loop drift with
   nothing observing it (`TAG_LOST_GRACE_S = 1.0` s at 0.3 m/s ≈ 33 cm).
   - [x] **BASELINE, 2026-08-10** (`WatchAprilTag_20260810_140629`), held steady
     indoors, t = 13–43 s:

     | | |
     |---|---|
     | detection | **160/160 frames = 100%**, zero drops |
     | range | z median **1.53 m** (1.50–1.55) |
     | decode margin | median **47.9**, spread 46.2–48.9 |
     | hand steadiness | x/y ±4–5 cm, z ±1.1 cm |

     Margin is healthy and remarkably tight — comparable to the 52.0 measured
     outdoors at ~1 m, with no marginal decodes anywhere. **This is the number to
     compare against** when detection later feels worse.
   - Read it with two caveats. **Indoors the exposure ran 17.2 ms**, over the blur
     ceiling — holding still hid that completely, and the same run with the quad
     moving would look far worse (outdoors it self-corrects to 0.96 ms). And 100%
     while STATIONARY says nothing about detection while the quad is correcting;
     that needs the FC powered so `smear_px` fills in.
   - Range sweep (3 m, 4 m) **deliberately skipped** — the goal is ~2 m operation,
     so the ceiling does not matter yet. Cell size is ~11 px at 2.4 m and ~6.7 px
     at 4 m, so 4 m is the band that would actually strain it if that changes.
3. **One outdoor run with the FC on USB** — `python3 tools/WatchAprilTag.py --no-video`
   (no `--no-mavlink`). Fills in `tilt_dps` / `smear_px`, which have read
   `not measured` in every run so far, and confirms the smear arithmetic against
   real rates rather than dataflash estimates.
4. **Then** the gate below, and §2 powered.

---

### Suggested order

**Gate — cleared as of 2026-08-10 except IMU1:**
1. ~~Inspect the airframe~~ — done, fine.
2. ~~Stabilize hover, validate the retune~~ — done in flight, `e291d61` (log 82 → 83).
3. ~~`MOT_THST_HOVER` relearn, then AUTOTUNE~~ — measured at 0.147; AUTOTUNE not required.
4. **IMU1 accel is temperature-dependent and blocked arming in log 85.** Arm
   promptly after power-up; do not let it idle and self-heat while you set up.

**Then:**
4. Calibrate (#1) — props-off, can be done any time.
5. `BenchDryRun.py` — detection sanity, yaw sign, gains, FPS (#3, #4, #7, #8, #9).
6. `BenchTiltProbe.py` — roll/pitch signs (#2), tethered. *Needs the gate cleared.*
7. Press `c` in whichever bench tool you finished in — it writes the tuned
   flags/gains to `flight.toml`, which is what the flight scripts then read.
   (Check the file afterwards; the previous one is kept as `flight.toml.bak`.)
8. Props-off → tethered → free-flight, checking thrust/altitude (#5) and land handoff (#11) last.
