"""

time.monotonic() for time 

Begins after Guided_NOGPS is active

1. Get frame
2. Find tag
3. Derive pos estiamtes

"""


from pupil_apriltags import Detector

"""
For now going with temporary values optimal for close (< 3 meters) landing

May generate some kind of benchmark where I fly the quad over the tag in real life over various conditions, and derive optimal detector vals


nthreads is 3 to be conservative, if performance is suffering even after compromising quad decimate, switch to 4 and ensure it doesn't interfere with control
Quad decimate is 2.0, if detection is suffering, switch to 1.0, and if perforance is suffering, settle for 1.5
Quad sigma .4 because we're going with lower landings initially so tag is big, will decrease as we progress higher


"""

from search_detect_land import Platform

class DetectLandingPlatform:

    def __init__(self, settings, tick):
        self.settings = settings
        self.cam = tick.cam
        self.at_detector = Detector(
            families="tag36h11",
            nthreads=3,
            quad_decimate=2.0,
            quad_sigma=.4,
            refine_edges=1,
            decode_sharpening=.25,
            debug=0
        )
        self.tick = tick
        self.detections = None
    
    # reads a frame and detects tag, returns frame and detection of tag when detected
    def search_tag(self):
        frame = self.tick.frame
        self.detections = self.at_detector.detect(
            img=frame.gray,
            estimate_tag_pose=True,
            camera_params=self.cam.camera_params,
            tag_size=self.settings.TAG_SIZE
        )

        return (frame, self.detections) if self.detections else None

