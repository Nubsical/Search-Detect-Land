"""Frame sources with one interface: pi.PiCamera (real quad) and sim.SimCamera (Gazebo).

Platform.open_camera() picks one. Deliberately imports neither here, so a sim run
never needs picamera2 and a Pi run never needs gz-transport.
"""
