"""

TODO today: 
- have tag detection working
"""

from pymavlink import mavutil
import argparse

from enum import Enum, auto

from search_detect_land import comms, config, settings

class State(Enum):
    WAIT_FOR_GUIDED_NOGPS = auto()
    SEARCH_TAG = auto()
    CENTER = auto()
    DESCEND = auto()
    LAND = auto()

def check_mode_guided_nogps():
    while(True):
        message = recv_match(type='HEARTBEAT', blocking=False)
    message_source_type = message.type

    # check if source is from the quad
    if message_source_type != mavutil.mavlink.MAV_TYPE_QUADROTOR:
        #either call itself or proceed with code
    
    # returns whether mode is guided nogps
    return message.custom_mode == mavutil.mavlink.COPTER_MODE_GUIDED_NOGPS

def wait_for_guided_nogps(mav):
    # Get current flight mode, filtering for packets sent by quadcopter flight controller specifically (2)
    seen_other_mode = False
    while True:
        message = mav.recv_match(type='HEARTBEAT', blocking=True, timeout=None)
        message_source_type = message.type

        # set current flight mode only if recieved from the quad
        if message_source_type != mavutil.mavlink.MAV_TYPE_QUADROTOR :
            continue
        current_flight_mode = message.custom_mode
        
        # proceed to wait tag state if message is guided_nogps (20) and was CHANGED to guided_nogps
        if current_flight_mode == mavutil.mavlink.COPTER_MODE_GUIDED_NOGPS and seen_other_mode:
            break
        
        if current_flight_mode != mavutil.mavlink.COPTER_MODE_GUIDED_NOGPS:
            seen_other_mode = True
    
    return State.SEARCH_TAG

def search_tag(mav, detection):
    frame_found = None
    while(check_mode_guided_nogps):
        frame = detection.search_tag()
        if frame and not frame_found:
            frame_found = frame.t
        if not frame:
            frame_found = None
        if frame_found and frame_found.t >= 1.0:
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

    # initialize detection/start camera
    detection = DetectLandingPlatform(settings)

    # set initial state to wait for guided no gps
    state = State.WAIT_FOR_GUIDED_NOGPS

    while(message):
        message = recv_match(type='HEARTBEAT', blocking=False)


    while True:
        match state:
            case State.WAIT_FOR_GUIDED_NOGPS:
                print("waiting for guided_nogps")
                state = wait_for_guided_nogps(mav)
            case State.SEARCH_TAG:
                print("searching tag")
                state = search_tag(mav, detect_landing_platform)
                pass
            case State.CENTER:
                # center actions
                pass
            case State.DESCEND:
                # descend actions
                pass
            case State.LAND:
                # land actions
                pass
            
            
 
if __name__ == "__main__":
    main()





