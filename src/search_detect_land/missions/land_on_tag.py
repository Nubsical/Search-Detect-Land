"""

TODO today: 
- code up initial connection code with premade stuff
- get a fsm structure down.

"""

from pymavlink import mavutil
import argparse

from enum import Enum, auto

from search_detect_land import comms, config, settings

class State(Enum):
    WAIT_FOR_GUIDEDNGPS = auto()
    SEARCH_TAG = auto()
    CENTER = auto()
    DESCEND = auto()
    LAND = auto()




def main():
    # changes settings depending on flag
    parser = argparse.ArgumentParser()
    config.config_args(parser)
    args = parser.parse_args()
    config.load_from_args(args, None, settings)

    # connect to drone or sim
    mav = comms.connect(settings, None)

    # set initial state to wait for guided no gps
    state = State.WAIT_FOR_GUIDEDNGPS

    step_state = False

    while True:
        match state:
            case State.WAIT_FOR_GUIDEDNGPS:
                """
                - see current mode
                - 
                """
                pass
            case State.SEARCH_TAG
                # search tag actions
                pass
            case State.CENTER
                # center actions
                pass
            case State.DESCEND
                # descend actions
                pass
            case State.LAND 
                # land actions
                pass
            
            
 
if __name__ == "__main__":
    main()





