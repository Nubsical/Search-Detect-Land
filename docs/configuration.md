# Configuration (`flight.toml`)

Every tunable has a default in code: `settings.py` for the platform/camera
setup, and the mission module for gains and gates. `config.py` can override a
whitelisted subset of them from `flight.toml` at the project root.

**No `flight.toml` = the code defaults, exactly.** Nothing ships one; the bench
tools create it when you press `c`.

Why it exists: changing a gain used to mean editing the flight script by hand in
the field, where a typo is a syntax error at best and a silently wrong sign at
worst. It also let an indoor bench setup and an outdoor flight setup coexist,
and keeps "retuned a gain" separate from "changed control logic" in git history.

## File format

```toml
# flight.toml, at the project root
[aircraft]              # measured facts about THIS airframe
invert_roll  = true
invert_pitch = true
tag_size     = 0.125

[tuning]                # gains and thresholds
kp_tilt = 4.0
kd_tilt = 4.0

[profile.indoor]        # optional, applied on top with --profile indoor
manual_exposure_us = 4000
manual_gain        = 11.0
```

- Keys are the lower-case constant names. `SCHEMA` in `config.py` lists the
  ones `settings.py` owns (tag, link, exposure/focus). A mission adds its own
  by defining `CONFIG_SCHEMA` (same shape) on the module it passes to
  `config.load_from_args()`, as `old_missions/LandOnAprilTag.py` does. The
  ranges are typo guards (e.g. stop an 80 in `max_tilt_deg`), not tuning
  advice. To go past one, change the default in code.
- Keys the running mission doesn't declare are skipped and listed in the log,
  so one `flight.toml` serves every mission. Saving (`c`) writes them back
  unchanged.
- Load order: `[aircraft]`, `[tuning]`, then `[profile.<name>]`. Later wins.
- A profile can set any key. This is how the indoor and outdoor exposure
  settings coexist: indoor values are about 5 stops too bright outdoors.
- `target_tag_id = -1` means "any tag" (TOML has no null).
- Unknown keys, unknown sections, wrong types, out-of-range values, or a
  `--profile` that doesn't exist are all errors. The script refuses to run
  rather than guess.

## Command-line flags

`config.config_args(parser)` adds these to any script:

| Flag | Effect |
|---|---|
| `--config PATH` | read this file instead of the default `flight.toml` |
| `--profile NAME` | also apply `[profile.NAME]` |
| `--no-config` | ignore `flight.toml`, use code defaults |
| `--sim` | Gazebo camera + SITL link (see [simulation.md](simulation.md)); applied *after* the config, so the sim link always wins |

## Saving (`c` in the bench tools)

`config.save` writes the module's current values back to `flight.toml`:

- The previous file is copied to `flight.toml.bak`. Comments you added to the
  file are lost, so keep reasoning in code or docs, not in the TOML.
- Existing `[profile.*]` sections are carried through.
- With `--profile X` active, keys that profile already declares are saved into
  `[profile.X]` and the base sections keep their old values. Otherwise a
  one-off indoor session would make indoor exposure the outdoor default, which
  blows the tag to solid white in daylight.
- Under `--sim`, `connection_string`/`baud_rate` are not saved, so a sim tuning
  session can't point the real quad at `127.0.0.1`.

## Deliberately not overridable

These stay in code because they are decisions with reasoning attached, not
knobs:

| Constant | Why |
|---|---|
| `TYPE_MASK` | Must be 0. A partial body-rate mask makes ArduPilot discard every attitude message (see README, "Attitude commands that the FC silently discarded"). |
| `SEND_HZ`, `HOVER_THRUST`, `DESCEND_THRUST` | Command rate and thrust/climb-rate mapping; tied to `GUID_TIMEOUT` and the `GUID_OPTIONS` "thrust as thrust" bit. |
| `COMMIT_ALT_M`, `COMMIT_LOST_S`, `MIN_TRACK_ALT_M` | Landing hand-off gates, measured from where the tag drops out of view. |
| `CAM_RES`, `SENSOR_MODE` | Changing them invalidates the camera calibration. Recalibrate instead (`tools/CalibrateCamera.py`). |
