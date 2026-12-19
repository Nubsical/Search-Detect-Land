"""

Changing a gain meant editing the entire flight script, BenchDryRun would
print a config block, and you would type it into LandOnAprilTag.py
standing in a hot ahh field next to a live quad. A typo would result in a syntax error at
best and a silently wrong sign at worst. It also meant `git log
LandOnAprilTag.py` could never distinguish "I retuned a gain" from "I changed
control logic", and there was exactly one place to put a number, so an indoor
bench setup and an outdoor flight could not coexist.

So: the constants in LandOnAprilTag.py stay exactly where they are, WITH their
comments -- they are the DEFAULTS, and they remain the documentation. This file
optionally overrides a whitelisted subset of them from `flight.toml` at the
project root.

  !!  NO CONFIG FILE = TODAY'S BEHAVIOUR, EXACTLY.  !!
  Nothing ships a flight.toml. If the file is absent, every value comes from
  LandOnAprilTag.py as before. The bench tools create the file when you press
  'c'. That way adding this module changed no flown behaviour on day one.

What is NOT overridable, on purpose
-----------------------------------
Three things stay in code because they are DECISIONS with reasoning attached,
not knobs, and a text file is one typo away from undoing a flight's worth of
diagnosis:

  TYPE_MASK        0 is a correctness constraint. The comment in
                   LandOnAprilTag.py literally says do not simplify it back --
                   a partial body-rate mask makes ArduPilot discard every
                   message AND re-init guided mode. Not a tunable.
  SEND_HZ,         command rate and the thrust/climb-rate mapping. Safety
  HOVER_THRUST,    reasoning attached; GUID_TIMEOUT and the GUID_OPTIONS
  DESCEND_THRUST   "thrust as thrust" bit both bear on these.
  COMMIT_ALT_M,    the landing hand-off gates. Measured from the tag's
  COMMIT_LOST_S,   dropout geometry, not tuned by feel.
  MIN_TRACK_ALT_M
  CAM_RES,         changing these invalidates the camera calibration, which
  SENSOR_MODE      silently biases every pose (and so every altitude gate).
                   Recalibrate instead -- see CalibrateCamera.py.

File format
-----------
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

Keys are the lower-case form of the constant name. Load order is
[aircraft], then [tuning], then [profile.<name>] -- later wins. A profile may
set any key from either section, which is the point: the exposure values that
are right for a dark room are ~5 stops over outdoors, and this is how those two
setups stop having to overwrite each other.

Usage
-----
    from search_detect_land import FlightConfig
    FlightConfig.load_from_args(args, log, L)      # after parsing, before use

    parser = FlightConfig.config_args(parser)      # adds --config/--profile/
                                                   # --no-config
"""

import shutil
import tomllib
from pathlib import Path

CONFIG_NAME = "flight.toml"

# Type tags for the schema below. `bool` is checked before `int` everywhere,
# because in Python bool IS an int and `True` would otherwise sail through an
# int field.
BOOL, INT, FLOAT, STR = bool, int, float, str

# The whitelist. name -> (type, min, max); None for an unbounded end.
#
# The bounds are not tuning advice, they are TYPO GUARDS. They exist so that a
# slipped keystroke in a text file cannot command something violent -- e.g. an
# 80 in max_tilt_deg. If you have a real reason to exceed one, change the
# constant in LandOnAprilTag.py, where the comment explaining why lives.
SCHEMA = {
    "aircraft": {
        # Sign conventions -- BenchTiltProbe/BenchDryRun produce exactly these.
        "invert_roll":        (BOOL,  None, None),
        "invert_pitch":       (BOOL,  None, None),
        "swap_xy":            (BOOL,  None, None),
        "invert_yaw":         (BOOL,  None, None),
        # Camera mounting lever arm (metres, camera frame).
        "setpoint_x_m":       (FLOAT, -1.0, 1.0),
        "setpoint_y_m":       (FLOAT, -1.0, 1.0),
        # The physical tag. A wrong value does not stop detection -- it
        # silently scales z, and every altitude gate is fed by that z.
        "tag_size":           (FLOAT, 0.01, 2.0),
        # -1 (or any negative) means "accept any tag id" == TARGET_TAG_ID None.
        "target_tag_id":      (INT,   -1,   None),
        # Link.
        "connection_string":  (STR,   None, None),
        "baud_rate":          (INT,   1200, 3000000),
    },
    "tuning": {
        # Horizontal PD controller.
        "kp_tilt":            (FLOAT, 0.0,  20.0),
        "kd_tilt":            (FLOAT, 0.0,  20.0),
        "max_tilt_deg":       (FLOAT, 0.5,  25.0),
        # Yaw alignment.
        "kp_yaw":             (FLOAT, 0.0,  5.0),
        "max_yaw_rate_degs":  (FLOAT, 1.0,  90.0),
        # Gates.
        "centre_tol_m":       (FLOAT, 0.01, 1.0),
        "yaw_tol_deg":        (FLOAT, 1.0,  45.0),
        # Attitude de-rotation.
        "derotate":           (BOOL,  None, None),
        "derotate_max_tilt_deg": (FLOAT, 5.0, 80.0),
        # Detector.
        "quad_decimate":      (FLOAT, 1.0,  4.0),
        "quad_sigma":         (FLOAT, 0.0,  2.0),
        "nthreads":           (INT,   1,    8),
        # Exposure / focus. This is the block a profile usually overrides.
        "max_exposure_us":    (INT,   0,    100000),
        "manual_exposure_us": (INT,   0,    100000),
        "manual_gain":        (FLOAT, 1.0,  32.0),
        "exposure_value":     (FLOAT, -8.0, 8.0),
        "ae_constraint_mode": (INT,   0,    3),
        "af_mode":            (INT,   0,    2),
        "lens_position":      (FLOAT, 0.0,  10.0),
        "blur_ceiling_us":    (INT,   100,  50000),
    },
}

# Written into a generated file so the next person (you, in three months) does
# not have to come back here to remember what may go in it.
_FILE_HEADER = """\
# flight.toml -- overrides for the Search-Detect-Land tunables.
#
# Generated by the bench tools ('c' key). Any COMMENTS YOU ADD HERE ARE LOST
# the next time a tool rewrites this file (the previous version is kept as
# flight.toml.bak). The reasoning for every value lives next to the constant
# in src/search_detect_land/LandOnAprilTag.py -- that is still the place to
# read, and the place to write anything worth keeping.
#
# Delete this file to go back to the defaults in LandOnAprilTag.py.
#
# Load order: [aircraft], [tuning], then [profile.<name>] with --profile NAME.
"""


class ConfigError(Exception):
    """Bad config file. Raised rather than flown."""


def default_path():
    """<project root>/flight.toml"""
    return Path(__file__).resolve().parents[2] / CONFIG_NAME


# ======================================================================
# READING
# ======================================================================

def _say(log, msg, *args):
    (log.event if log is not None else print)(msg % args if args else msg)


def _spec_for(key):
    for section in SCHEMA.values():
        if key in section:
            return section[key]
    return None


def _coerce(key, value, where):
    """Validate one key against the schema. Returns the value to assign."""
    spec = _spec_for(key)
    if spec is None:
        known = sorted(k for s in SCHEMA.values() for k in s)
        raise ConfigError(
            f"{where}: '{key}' is not an overridable setting.\n"
            f"  Overridable: {', '.join(known)}\n"
            f"  Some constants are deliberately code-only (TYPE_MASK, SEND_HZ, "
            f"HOVER_THRUST, DESCEND_THRUST, the COMMIT_*/MIN_TRACK_* landing "
            f"gates, CAM_RES/SENSOR_MODE) -- see FlightConfig.py's docstring.")

    typ, lo, hi = spec
    # bool first: isinstance(True, int) is True, so an int check would pass it.
    if typ is BOOL:
        if not isinstance(value, bool):
            raise ConfigError(f"{where}: '{key}' must be true or false, "
                              f"got {value!r}")
    elif typ is INT:
        if isinstance(value, bool) or not isinstance(value, int):
            raise ConfigError(f"{where}: '{key}' must be a whole number, "
                              f"got {value!r}")
    elif typ is FLOAT:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ConfigError(f"{where}: '{key}' must be a number, "
                              f"got {value!r}")
        value = float(value)        # TOML `4` is an int; the code wants 4.0
    elif typ is STR:
        if not isinstance(value, str):
            raise ConfigError(f"{where}: '{key}' must be a quoted string, "
                              f"got {value!r}")

    if lo is not None and value < lo:
        raise ConfigError(f"{where}: '{key}' = {value} is below the sanity "
                          f"floor of {lo}. If that is deliberate, change the "
                          f"constant in LandOnAprilTag.py instead.")
    if hi is not None and value > hi:
        raise ConfigError(f"{where}: '{key}' = {value} is above the sanity "
                          f"ceiling of {hi}. If that is deliberate, change the "
                          f"constant in LandOnAprilTag.py instead.")
    return value


def read(path, profile=None):
    """Parse and validate a config file. Returns {CONSTANT_NAME: value}.

    Does not touch any module -- `apply` does that. Raises ConfigError on
    anything malformed, unknown or out of range: a config we cannot understand
    is a reason to refuse, not to guess and fly.
    """
    path = Path(path)
    try:
        with open(path, "rb") as f:
            doc = tomllib.load(f)
    except tomllib.TOMLDecodeError as exc:
        raise ConfigError(f"{path.name}: not valid TOML -- {exc}") from None

    resolved = {}

    def take(table, where):
        for key, value in table.items():
            resolved[key] = _coerce(key, value, where)

    for section in ("aircraft", "tuning"):
        table = doc.get(section)
        if table is None:
            continue
        if not isinstance(table, dict):
            raise ConfigError(f"{path.name}: [{section}] must be a section")
        take(table, f"{path.name} [{section}]")

    profiles = doc.get("profile", {}) or {}
    if profile is not None:
        table = profiles.get(profile)
        if table is None:
            available = ", ".join(sorted(profiles)) or "none defined"
            # Refusing matters here: silently falling back to the defaults
            # would fly a DIFFERENT camera setup than the one you asked for,
            # and the indoor/outdoor exposure difference is ~5 stops.
            raise ConfigError(
                f"{path.name}: no [profile.{profile}] section "
                f"(available: {available})")
        take(table, f"{path.name} [profile.{profile}]")

    # Unknown top-level keys are a typo'd section name; say so rather than
    # silently applying nothing.
    for key in doc:
        if key not in ("aircraft", "tuning", "profile"):
            raise ConfigError(
                f"{path.name}: unknown top-level section '{key}' "
                f"(expected [aircraft], [tuning] or [profile.<name>])")

    out = {k.upper(): v for k, v in resolved.items()}
    # TOML has no null, so a negative id means "any tag" -- which is what
    # TARGET_TAG_ID = None means to the detection filter. Normalise here so the
    # returned dict is already what will be assigned, and what gets logged.
    if out.get("TARGET_TAG_ID") is not None and out["TARGET_TAG_ID"] < 0:
        out["TARGET_TAG_ID"] = None
    return out


def apply(values, module):
    """Assign resolved values onto a module (normally LandOnAprilTag).

    Returns only the names whose value actually CHANGED. A file written by the
    bench tools contains every whitelisted key, so "30 settings overridden" is
    both true and useless -- what you want in a log is the handful that differ
    from the defaults compiled into LandOnAprilTag.py.
    """
    changed = {}
    for name, value in values.items():
        if getattr(module, name, object()) != value:
            changed[name] = value
        setattr(module, name, value)
    refresh_derived(module)
    return changed


def refresh_derived(module):
    """Recompute values that are DERIVED from others at import time.

    LandOnAprilTag does `SEND_PERIOD = 1.0 / SEND_HZ` at module level, so the
    division happens once, when the module loads. Anything that later changes
    SEND_HZ -- this file, or WatchAprilTag's CLI overrides -- would leave
    SEND_PERIOD holding the old answer, and the override would appear to do
    nothing at all. SEND_HZ is not currently overridable, so this is insurance
    rather than a fix; keep it in step if you add a derived value.
    """
    send_hz = getattr(module, "SEND_HZ", None)
    if send_hz:
        module.SEND_PERIOD = 1.0 / send_hz


def load(module, path=None, profile=None, log=None, required=False):
    """Read + apply a config file if there is one. Returns the applied dict.

    An ABSENT default file is normal and silent -- that is the "no config =
    code defaults" case. An absent file that was asked for BY PATH is an error,
    and so is a malformed one.
    """
    explicit = path is not None
    path = Path(path) if explicit else default_path()

    if not path.exists():
        if explicit or required:
            raise ConfigError(f"No config file at {path}")
        if profile is not None:
            raise ConfigError(
                f"--profile {profile} was given but there is no {path.name} "
                f"at {path.parent} to read it from.")
        return {}

    values = read(path, profile=profile)
    changed = apply(values, module)
    where = f"{path.name}{f' [profile.{profile}]' if profile else ''}"
    if changed:
        _say(log, "Config: %s -- %d of %d setting%s differ from the "
                  "LandOnAprilTag.py defaults: %s",
             where, len(changed), len(values),
             "" if len(values) == 1 else "s",
             ", ".join(f"{k}={v!r}" for k, v in sorted(changed.items())))
    else:
        _say(log, "Config: %s -- read %d setting%s, all matching the "
                  "LandOnAprilTag.py defaults.",
             where, len(values), "" if len(values) == 1 else "s")
    return values


# ======================================================================
# WRITING  (what the bench tools' 'c' key calls)
# ======================================================================

def _fmt(value):
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, str):
        return '"%s"' % value.replace('"', '\\"')
    if isinstance(value, float):
        return repr(value)
    return str(value)


def _current(module, key):
    """The module's live value for a schema key, in TOML-writable form."""
    value = getattr(module, key.upper())
    if key == "target_tag_id" and value is None:
        return -1                      # TOML has no null; -1 means "any"
    typ = _spec_for(key)[0]
    if typ is FLOAT:
        return float(value)
    return value


def save(module, path=None, profile=None, log=None):
    """Write the module's CURRENT values to flight.toml. Returns the path.

    This is the other half of the point: BenchDryRun and BenchTiltProbe tune
    values live, and pressing 'c' used to print a block for you to hand-type
    into the flight script. Now it writes the file the flight script reads.

    Existing [profile.*] sections are carried through, because they hold the
    setups this run is NOT using and clobbering them would be a nasty surprise.
    Comments are not -- the previous file is copied to .bak first.

    A PROFILE IS ACTIVE (--profile indoor)
    --------------------------------------
    Then the module's live values include that profile's overrides, and writing
    them all into [tuning] would quietly promote them to defaults for every
    future run. That is not a hypothetical: the indoor exposure values are ~5
    stops over outdoors, and pinning them in daylight blows the tag to solid
    white -- the exact failure the AeConstraintMode/EXPOSURE_VALUE work fixed.

    So the keys the profile ALREADY DECLARES are treated as belonging to it:
    they are updated in place inside [profile.<name>], and the base sections
    keep whatever they said before (or omit the key, which falls through to the
    LandOnAprilTag.py default). Everything else saves to the base as normal.
    """
    path = Path(path) if path is not None else default_path()

    # Preserve what is already in the file. Read it as data, since tomllib
    # cannot round-trip the text.
    existing_profiles = {}
    base_prev = {}
    if path.exists():
        try:
            with open(path, "rb") as f:
                doc = tomllib.load(f)
            existing_profiles = doc.get("profile", {}) or {}
            for section in ("aircraft", "tuning"):
                table = doc.get(section)
                if isinstance(table, dict):
                    base_prev.update(table)
        except tomllib.TOMLDecodeError:
            # Unparseable: do not silently drop whatever is in there. The .bak
            # below is the only copy, so say so loudly.
            _say(log, "!! %s is not valid TOML -- rewriting it. The old text "
                      "is kept as %s.bak", path.name, path.name)

    if profile is not None and profile not in existing_profiles:
        existing_profiles[profile] = {}

    # Keys the active profile owns -- see the docstring.
    owned = set(existing_profiles.get(profile, {})) if profile else set()
    # Under --sim the live connection settings are the SIMULATOR's. Saving them
    # would point the real quad at 127.0.0.1 on its next flight, so those keys
    # keep whatever the file already said (or stay out of it) -- Platform.py.
    platform_owned = set()
    if getattr(module, "PLATFORM", "real") != "real":
        from search_detect_land import Platform
        platform_owned = set(Platform.PLATFORM_KEYS)

    lines = [_FILE_HEADER]
    for section, keys in SCHEMA.items():
        lines.append(f"\n[{section}]")
        for key in keys:
            if key in owned or key in platform_owned:
                # Live value belongs to the profile; keep the base as it was,
                # or leave the key out so the code default applies.
                if key in base_prev:
                    lines.append(f"{key} = {_fmt(base_prev[key])}")
                continue
            lines.append(f"{key} = {_fmt(_current(module, key))}")
    for name in sorted(existing_profiles):
        lines.append(f"\n[profile.{name}]")
        for key in existing_profiles[name]:
            # The ACTIVE profile's keys take the live (just-tuned) values; any
            # other profile is carried through untouched.
            value = (_current(module, key)
                     if name == profile and key not in platform_owned
                     else existing_profiles[name][key])
            lines.append(f"{key} = {_fmt(value)}")
    text = "\n".join(lines) + "\n"

    if owned:
        _say(log, "Config: %d setting%s saved into [profile.%s] rather than "
                  "the base (%s) -- the base keeps its own values, so an "
                  "indoor profile cannot become the outdoor default.",
             len(owned), "" if len(owned) == 1 else "s", profile,
             ", ".join(sorted(owned)))

    if platform_owned:
        _say(log, "Config: %s run -- %s NOT saved (they are the simulator's); "
                  "the file keeps its own.", module.PLATFORM.upper(),
             ", ".join(sorted(platform_owned)))

    if path.exists():
        try:
            shutil.copy2(path, path.with_suffix(path.suffix + ".bak"))
        except OSError as exc:
            _say(log, "!! Could not back up %s (%s) -- writing anyway.",
                 path.name, exc)
    path.write_text(text)
    _say(log, "Config written -> %s  (previous kept as %s.bak)",
         path, path.name)
    return path


# ======================================================================
# CLI GLUE
# ======================================================================

def config_args(parser):
    """Add --config / --profile / --no-config to a script."""
    parser.add_argument("--config", default=None, metavar="PATH",
                        help=f"override settings from this TOML file "
                             f"(default: {CONFIG_NAME} at the project root, "
                             f"if it exists)")
    parser.add_argument("--profile", default=None, metavar="NAME",
                        help="also apply the [profile.NAME] section (e.g. "
                             "indoor / outdoor)")
    parser.add_argument("--no-config", action="store_true",
                        help=f"ignore {CONFIG_NAME} entirely and use the "
                             f"defaults compiled into LandOnAprilTag.py")
    parser.add_argument("--sim", action="store_true",
                        help="fly the simulator instead of the quad: Gazebo "
                             "camera + SITL link (see Platform.py). Tuning "
                             "from the config still applies.")
    return parser


def load_from_args(args, log, module):
    """Resolve --config/--profile/--no-config/--sim and apply. Returns the dict.

    Call this BEFORE log.config(...) so a run's log records the values that
    actually flew, and before PiCamera.start()/build_detector(), which read these
    module globals when they are called.
    """
    if getattr(args, "no_config", False):
        _say(log, "Config: --no-config, using LandOnAprilTag.py defaults.")
        values = {}
    else:
        values = load(module, path=getattr(args, "config", None),
                      profile=getattr(args, "profile", None), log=log)
    # AFTER the config, so the sim's link/camera win over anything the file
    # says -- see Platform.py.
    if getattr(args, "sim", False):
        from search_detect_land import Platform
        Platform.apply(module, "sim", log)
    return values
