"""Ground tools: bench checks, camera calibration, tag watching and FC log fetching.

BenchDryRun and WatchAprilTag send nothing to the FC; BenchTiltProbe DOES command it
(gently, one axis). FetchFcLogs pulls the FC's own .BIN logs.
Run one directly, e.g. `python tools/BenchDryRun.py`.
"""
