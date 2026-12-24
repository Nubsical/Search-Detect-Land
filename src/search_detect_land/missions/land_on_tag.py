from pymavlink import mavutil
import argparse

from enum import Enum, auto

from search_detect_land import comms, config, settings
from search_detect_land.detect_landing_platform import DetectLandingPlatform
import time


class State(Enum):
    WAIT_FOR_GUIDED_NOGPS = auto()
    SEARCH_TAG = auto()
    CENTER = auto()
    DESCEND = auto()
    LAND = auto()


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
        

def wait_for_guided_nogps(mav, msgs):
    # Get current flight mode, filtering for packets sent by quadcopter flight controller specifically (2)
    seen_other_mode = False

    while True:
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

def search_tag(mav, msgs, detection):
    frame_found = None
    while(check_mode_guided_nogps(mav, msgs)):
        frame = detection.search_tag()
        if frame and not frame_found:
            frame_found = frame
        if not frame:
            frame_found = None
        if frame_found:
            elapsed = time.monotonic() - frame_found.t
            print(f"time since frame with tag detected: {elapsed}")
            if elapsed >= 1.0: 
                return State.CENTER

        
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

    # initialize detection/start camera
    detection = DetectLandingPlatform(settings)

    # set initial state to wait for guided no gps
    state = State.WAIT_FOR_GUIDED_NOGPS



    while True:
        match state:
            case State.WAIT_FOR_GUIDED_NOGPS:
                print("waiting for guided_nogps")
                state = wait_for_guided_nogps(mav, msgs)
            case State.SEARCH_TAG:
                print("searching tag")
                state = search_tag(mav, msgs, detection)
            case State.CENTER:
                print("centering")
            case State.DESCEND:
                # descend actions
                pass
            case State.LAND:
                # land actions
                pass
            
            
 
if __name__ == "__main__":
    main()





