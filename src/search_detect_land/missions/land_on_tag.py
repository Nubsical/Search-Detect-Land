from pymavlink import mavutil
import argparse

from enum import Enum, auto

from search_detect_land import comms, config, settings, Platform
from search_detect_land.detect_landing_platform import DetectLandingPlatform
from search_detect_land.camera.pi import PiCamera, Frame
from search_detect_land.camera.sim import SimCamera
from search_detect_land.viewer import Viewer


import time

from dataclasses import dataclass

import os
import cv2


class State(Enum):
    WAIT_FOR_GUIDED_NOGPS = auto()
    SEARCH_TAG = auto()
    CENTER = auto()
    DESCEND = auto()
    LAND = auto()

# universal varying data passed down classes 
@dataclass
class Tick:
    frame: Frame = None
    cam: PiCamera | SimCamera | None = None


def check_mode_guided_nogps(mav, msgs):
    #drain messages
    received_message = True
    while received_message:
        received_message = mav.recv_msg()
    
    #set to latest drone heartbeat
    try:
        heartbeat = msgs['HEARTBEAT']
        return heartbeat.custom_mode == mavutil.mavlink.COPTER_MODE_GUIDED_NOGPS
    except:
        print("no heartbeats received from drone yet")
        return False
        

def wait_for_guided_nogps_state(mav, msgs, tick, viewer):
    # Get current flight mode, filtering for packets sent by quadcopter flight controller specifically (2)
    
    seen_other_mode = False

    while True:
        tick.frame = tick.cam.read()
        viewer.gen_frame_gui()
        
        mode_guided_nogps = check_mode_guided_nogps(mav, msgs)
        try:
            current_flight_mode = msgs['HEARTBEAT'].custom_mode
        except:
            print("no heartbeats received from drone yet")
            continue
        
        # proceed to wait tag state if message is guided_nogps (20) and was CHANGED to guided_nogps
        if current_flight_mode == mavutil.mavlink.COPTER_MODE_GUIDED_NOGPS and seen_other_mode:
            break
    
        if current_flight_mode != mavutil.mavlink.COPTER_MODE_GUIDED_NOGPS:
            seen_other_mode = True
    
    return State.SEARCH_TAG

def search_tag_state(mav, msgs, detection, tick, viewer):
    frame_found = None

    # move to next state if a tag is consistantly detected for >= 1 second
    while(check_mode_guided_nogps(mav, msgs)):
        tick.frame = tick.cam.read()
        # 0: frame, 1: detection
        detection_tuple = detection.search_tag()

        if detection_tuple and not frame_found:
            frame_found = detection_tuple[0]

        if not detection_tuple:
            frame_found = None

        if frame_found:
            elapsed = time.monotonic() - frame_found.t
            print(f"time since frame with tag detected: {elapsed}")
            if elapsed >= 1.0: 
                return State.CENTER
            
        viewer.gen_frame_gui()
        
    return State.WAIT_FOR_GUIDED_NOGPS


def main():
    # changes settings depending on flag
    parser = argparse.ArgumentParser()
    config.config_args(parser)
    args = parser.parse_args()
    config.load_from_args(args, None, settings)

    # connect to drone or sim accordingly
    mav = comms.connect(settings, None) 

    # reference to fc specific messages dict
    msgs = mav.sysid_state[mav.sysid].messages

    cam = Platform.open_camera(settings, None).start()
    tick = Tick(cam=cam)

    viewer = Viewer(tick)

    # initialize detection/start camera
    detection = DetectLandingPlatform(settings, tick)

    # set initial state to wait for guided no gps
    state = State.WAIT_FOR_GUIDED_NOGPS

    
    try:
        while True:
            match state:
                case State.WAIT_FOR_GUIDED_NOGPS:
                    print("waiting for guided_nogps")
                    state = wait_for_guided_nogps_state(mav, msgs, tick, viewer)
                case State.SEARCH_TAG:
                    print("searching tag")
                    state = search_tag_state(mav, msgs, detection, tick, viewer)
                case State.CENTER:
                    print("centering")
                    tick.frame = tick.cam.read()
                    viewer.gen_frame_gui()
                case State.DESCEND:
                    # descend actions
                    pass
                case State.LAND:
                    # land actions
                    pass
    finally:
        cam.stop()
        cv2.destroyAllWindows()
            
            
 
if __name__ == "__main__":
    main()





