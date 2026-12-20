"""Setup the flight code runs on: link, mode names, tag, camera, recording.

No vision or control here; those belong to the mission. Pass this module to
the infrastructure, and read values at use time (settings.CAM_RES), since
config.py and --sim override them by setting attributes on it:

    config.load_from_args(args, log, settings)
    mav = comms.connect(settings, log)
    cam = Platform.open_camera(settings, log).start()

Why the camera values are what they are: docs/camera.md.
"""

from search_detect_land import Platform

# Link and camera type. --sim replaces these with Platform.PLATFORMS["sim"].
PLATFORM = "real"
CAMERA = Platform.PLATFORMS["real"]["CAMERA"]
CONNECTION_STRING = Platform.PLATFORMS["real"]["CONNECTION_STRING"]
BAUD_RATE = Platform.PLATFORMS["real"]["BAUD_RATE"]

# Flight modes (pymavlink names).
TARGET_MODE = 'GUIDED_NOGPS'    # missions only act in this mode (ch6 up)
LAND_MODE = 'LAND'              # handed off to for touchdown

# The tag.
TAG_SIZE = 0.125            # metres, black square edge length
TARGET_TAG_ID = None        # int to accept only that id; None = any

# Camera: Pi Camera Module 3 (IMX708). Recalibrate after changing CAM_RES,
# SENSOR_MODE or the camera module.
SENSOR_MODE = (2304, 1296)  # raw readout; must be a full-FOV native mode
CAM_RES = (2304, 1296)      # what the detector sees (<= SENSOR_MODE)

# Exposure. Short exposures prevent motion blur; see docs/camera.md.
MAX_EXPOSURE_US = 8000      # shutter cap with AE on; 0 = no cap
MANUAL_EXPOSURE_US = 0      # >0 pins the shutter with AE off (steady light only)
MANUAL_GAIN = 4.0           # only used with MANUAL_EXPOSURE_US
BLUR_CEILING_US = 4000      # exposure the tools flag as "long enough to blur"

# Keep the white tag from clipping to pure white.
AE_CONSTRAINT_MODE = 1      # 0=Normal 1=Highlight 2=Shadows 3=Custom
EXPOSURE_VALUE = -2.0       # AE compensation in stops; 0.0 = none

# Focus.
AF_MODE = 2                 # 0 = manual, 1 = auto, 2 = continuous
LENS_POSITION = 0.0         # dioptres (0 = infinity); only used when AF_MODE == 0

# Viewing and recording the annotated camera view.
SHOW_WINDOW = True          # live preview; turned off automatically without a display
RECORD_VIDEO = True         # logs/<script>_<stamp>.mp4
VIDEO_WIDTH = 960           # recording is downscaled to this width
VIDEO_FPS = 10.0
