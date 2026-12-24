import os
import cv2

from search_detect_land import Platform, config, settings, detect_landing_platform
import argparse

# class for window viewer, migrate to land on tag if annotations are more pratical in detect

class QuitInputted(Exception):
    pass

WIN = "camera"

class Viewer:

    def __init__(self, tick):

        self.show = settings.SHOW_WINDOW and bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
        if self.show:
            cv2.namedWindow(WIN, cv2.WINDOW_AUTOSIZE)

        self.cam = tick.cam
        self.tick = tick

    def gen_frame_gui(self):
        try:
            if self.show:
                view = cv2.resize(self.tick.frame.color, (960, 540))
                cv2.imshow(WIN, view)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    raise QuitInputted("q inputted, quit landing")
                
        except QuitInputted:
            raise
        except Exception as e:
            print(f"Error when generating frame in window: {e}")


    