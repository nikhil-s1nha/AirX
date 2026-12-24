"""Edit this file, save it, then run:   python3 host/auto_tune.py

Command-line flags still work and override anything here, but you should not need them.
"""

# ---- what to run ---------------------------------------------------------------------------
#   "autotune"  push P until the target, then tune D (about 14 spin-ups)
#   "ab"        compare set A and set B, in the order PATTERN, with REST seconds between runs
#   "manual"    prompt: type p6.5 / d0.39, press Enter to run one test, q to quit
MODE = "ab"

# ---- stand ---------------------------------------------------------------------------------
PORT = "/dev/cu.usbmodem11201"      # USB. For Wi-Fi: "socket://192.168.4.1:3333"
HOLD = 7.25                         # throttle during the test, percent (7.25 = 1450 us)
TARGET = 8.0                        # lean to command, degrees
DIRECTION = "v4"                    # v1..v4: which vane the stand leans toward
GYRO_FILTER = 10.0                  # sglpf, Hz
VANE_LIMIT = 40.0                   # degrees

# ---- A/B mode ------------------------------------------------------------------------------
A_P, A_D = 7.5, 0.62
B_P, B_D = 6.0, 0.368
PATTERN = "ABABA"                   # any run order of A and B, at most 12 runs
REST = 90                           # seconds between runs, motor off, so the battery recovers

# ---- manual mode ---------------------------------------------------------------------------
CUSTOM_P, CUSTOM_D = 6.5, 0.39      # where the prompt starts; type p7 or d0.5 to change them

# ---- autotune mode -------------------------------------------------------------------------
START_P, START_D = 5.0, 0.34        # where the search starts (None = the stand's current gains)
