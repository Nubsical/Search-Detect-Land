# Camera settings

The camera is a Raspberry Pi Camera Module 3 (Sony IMX708, standard lens,
~66° horizontal, with IR-cut filter) on a Raspberry Pi 5. It is tuned to detect
the tag from as high as possible. The values live in
`src/search_detect_land/settings.py`; this page explains them.

`tools/WatchAprilTag.py` prints the exposure, gain and clipped-pixel fraction
the camera *actually* produced, and exposes most of these as flags. Use it to
check that a setting took effect.

## Resolution

Detection range depends on how many pixels land on the tag, so resolution
matters more than frame rate. The IMX708 has two full-field-of-view readouts:

| Mode | Notes |
|---|---|
| 2304×1296, 2×2 binned | fast, low noise. **Used.** |
| 4608×2592, full 11.9 MP | about 2× the range, about 4× the CPU per frame |

- `SENSOR_MODE` is the raw readout. Keep it a full-FOV native mode or the lens
  calibration is no longer valid.
- `CAM_RES` is what the detector sees (`<= SENSOR_MODE`). To get more speed,
  lower `CAM_RES` before touching `quad_decimate`.
- **Recalibrate (`tools/CalibrateCamera.py`) at exactly `CAM_RES`** after any
  change, or every pose (and every altitude gate) will be wrong.
- Swapping to the Wide module (~102°) roughly halves the focal length: the tag
  resolves from about half the altitude but stays in frame closer to the
  ground. Recalibrate after any module swap.

## Motion blur and exposure

A tag that is sharp when still and mush when moving is motion blur, not a
detector problem. In decent light, auto-exposure (AE) will happily pick a
20 ms shutter and use the extra light for lower gain. For us that's the wrong
trade: the detector tolerates noise far better than blur.

- **`MAX_EXPOSURE_US`** caps the shutter by capping the frame duration. AE stays
  on and makes up with gain. It's a cap, not a guarantee: the sensor can't run
  a frame shorter than its mode allows (~18 ms at 2304×1296), so a lower value
  is silently clamped. `PiCamera.check_shutter_cap()` logs whether the cap is
  real.
- **`MANUAL_EXPOSURE_US`** turns AE off and pins the shutter and gain
  (`MANUAL_GAIN`). It always takes effect, but doesn't adapt to light at all.
- **`BLUR_CEILING_US`** isn't a camera setting. It's the exposure the tools flag
  as long enough to blur. At 4 ms, with fx = 1718 px and a p90 tilt rate of
  ~50°/s from the flight logs, the smear is about 6 px, under a third of a tag
  cell out to ~3 m.

Measured 2026-08-08, indoors, tag on a wall at ~1 m, camera shaken by hand
(`logs/WatchAprilTag_20260808_18*`):

| | Exposure | Gain | Detection rate | Decode margin at 0.85–1.10 m |
|---|---|---|---|---|
| A (AE) | 17.2 ms | 1.5 | 60.7% / 48.1% | 30.4 (p10 27.5, max 41.5) |
| B (pinned) | 4.0 ms | 10.9 | 95.7% | 42.9 (p10 39.1, max 55.6) |

B's worst decodes beat A's best, with 7× the sensor noise.

**Don't copy those values into a daylight flight.** 4 ms at gain 11 is right
for a dark room. Bright sun at f/1.8 is correctly exposed near 130 µs at gain 1,
so 4 ms outdoors is ~5 stops over, and gain can't go below 1. That blows the
tag to solid white. Overcast is near 2 ms. So AE stays on by default; use a
`flight.toml` profile for indoor settings (see [configuration.md](configuration.md)).

## Highlight clipping

The tag is white paper, usually the brightest thing in frame. AE drives the
scene *average* to mid-grey, so over grass or asphalt the paper clips to white,
bleeds into the black border, and there's no quad left to detect.

Measured on `logs/CenterOnAprilTag_20260730_150651.mp4`: grass averaged 140,
55% of the tag was ≥250, and the darkest pixel on the tag was 104, the same
brightness as the grass. 0 detections in 569 frames.

Two settings fix it, both leaving AE on:

- **`AE_CONSTRAINT_MODE = 1`** (Highlight): AE protects highlights instead of
  the average.
- **`EXPOSURE_VALUE = -2.0`**: biases AE down 2 stops. The video looks dark to a
  human; that's intended. -2.0 is a starting point, not a tuned value. Sweep it
  with `WatchAprilTag --ev` and watch `decision_margin`.

Result: clipped pixels went from 1.9% of the frame to 0.03%.

With `MANUAL_EXPOSURE_US` set, these AE controls are dropped and `MANUAL_GAIN`
is the clipping knob.

## Focus

`AF_MODE = 2` (continuous) because the distance changes a lot from altitude to
touchdown. The downside is that continuous AF can hunt during fast motion,
which looks just like motion blur. `AF_MODE = 0` with `LENS_POSITION = 0.0`
pins focus at infinity: sharp above about a metre, blurred at touchdown.
`LENS_POSITION` is in dioptres (1/m): 0 = infinity, 1 = 1 m, 2 = 0.5 m.

## Viewing and recording

- `SHOW_WINDOW`: live cv2 preview. It turns itself off with no display (e.g.
  plain SSH). `ssh -X` works but slows the loop; prefer the recording.
- `RECORD_VIDEO`: writes the same annotated frames to
  `logs/<script>_<stamp>.mp4` next to the `.log`/`.csv`. Use this for real
  flights. It's downscaled to `VIDEO_WIDTH` and kept real-time at `VIDEO_FPS`
  (see `flight_video.py`).
