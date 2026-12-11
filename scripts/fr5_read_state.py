#!/usr/bin/env python3
"""Read-only check of the Fairino FR5 connection from the RDK X5.

Connects with Fairino's Python SDK (v2.2.8, matching controller v3.9.8),
prints versions, joint angles, tool pose, error and safety state and the
gripper position, then disconnects. It sends no motion, gripper or
configuration command.

Usage:
    FR5_IP=<controller ip> python3 scripts/fr5_read_state.py
    python3 scripts/fr5_read_state.py --ip <controller ip> [--sdk ~/fairino_sdk]

The controller IP is passed in, never stored in the repository.
"""
import argparse
import os
import sys
import time


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--ip", default=os.environ.get("FR5_IP"),
                    help="controller IP (or set FR5_IP)")
    ap.add_argument("--sdk", default=os.path.expanduser("~/fairino_sdk"),
                    help="folder that contains the fairino/ package")
    args = ap.parse_args()
    if not args.ip:
        ap.error("give the controller IP with --ip or FR5_IP")

    sys.path.insert(0, args.sdk)
    from fairino import Robot  # noqa: E402

    robot = Robot.RPC(args.ip)
    time.sleep(1.0)  # let the state stream (port 20005) deliver a few packets

    def show(label, result):
        if isinstance(result, tuple) and result and result[0] == 0:
            value = result[1] if len(result) == 2 else result[1:]
            print(f"{label:28s} {value}")
        else:
            print(f"{label:28s} ERROR {result}")

    try:
        show("SDK version", robot.GetSDKVersion())
        show("Controller software", robot.GetSoftwareVersion())
        show("Joint angles [deg]", robot.GetActualJointPosDegree())
        show("Tool pose [mm, deg]", robot.GetActualTCPPose())
        show("Active tool number", robot.GetActualTCPNum())
        show("Motion done", robot.GetRobotMotionDone())
        show("Error code [main, sub]", robot.GetRobotErrorCode())
        show("Emergency stop", robot.GetRobotEmergencyStopState())
        show("Safety stop [SI0, SI1]", robot.GetSafetyStopState())
        show("Gripper [fault, position %]", robot.GetGripperCurPosition())
    finally:
        robot.CloseRPC()


if __name__ == "__main__":
    main()
