#!/usr/bin/env python3
"""Minimal fake ethercat_probe for unit-testing ProbeBridge (no hardware)."""
import json
import math
import sys
import threading
import time

args = sys.argv[1:]
if "--enable-j" in args:
    print("NERO_ENABLED index 8 (official)")
    sys.exit(0)
print("NERO_TELEOP_READY speed=10.000 deg/s percent=30")
sys.stdout.flush()
# Start at the centred teleop home pose (deg): [0, -85, 0, 105, 0, 0, 70]
state = [0.0, -85.0, 0.0, 105.0, 0.0, 0.0, 70.0]
width_um = 0
stop = False


def reader():
    global state, width_um, stop
    for line in sys.stdin:
        parts = line.split()
        if not parts:
            continue
        verb = parts[0]
        if verb == "T" and len(parts) == 8:
            state = [float(v) for v in parts[1:]]
        elif verb == "G" and len(parts) >= 3:
            width_um = int(parts[1])
        elif verb == "Q":
            stop = True
            break


threading.Thread(target=reader, daemon=True).start()
while not stop:
    msg = {"src": "teleop", "complete": True,
           **{f"j{i+1}": math.radians(state[i]) for i in range(7)},
           "ctrl_mode": 1, "arm_status": 0, "arm": "NORMAL", "mode": 1,
           "motion": 0, "err": 0, "enabled": True, "drive": [0] * 7,
           "gripper": {"width_um": width_um, "width_m": width_um / 1e6,
                       "force_mn": 0, "status": 0, "mode": 0,
                       "enabled": True, "zeroed": False}}
    print("NERO_JSON " + json.dumps(msg))
    sys.stdout.flush()
    time.sleep(0.05)
print("NERO_TELEOP_STOP")
