import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "python"))
from kcan_sdk_user_py import KcanUserSDK

#Target opening: 0.0 closed .. 1.0 fully open (82.8 mm)
OPENING = 1.0
JOINT_COUNT = 6  # the gripper is node 7, so the arm stays at 6

#Connect KCAN
sdk = KcanUserSDK(JOINT_COUNT)
if not sdk.connect("192.168.1.9", 20000, 20001):
    raise SystemExit("connect failed")

try:
    if not sdk.send_operational(7, 0.005):
        raise SystemExit("send_operational failed")

    while True:
        sdk.send_gripper_command(OPENING)
        g = sdk.get_gripper_state()
        print(f"\rpos {g.position:6.2f} mm  vel {g.velocity:+7.2f} mm/s  torque {g.torque:+.3f} Nm", end="", flush=True)
        time.sleep(0.005)
except KeyboardInterrupt:
    pass
finally:
    sdk.send_stop()
    sdk.disconnect()
