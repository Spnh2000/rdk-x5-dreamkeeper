#!/usr/bin/env python3
"""First motion test of the Fairino FR5 from the RDK X5 (arm session A1).

What it does, only with --move:
  1. checks that the arm is ready (automatic mode, enabled, no error, no
     e-stop or safety stop, standing still, gripper active and fault-free);
  2. moves the tool 50 mm straight up at 5 % speed and back
     to the start pose (same orientation, same tool and work-object frame);
  3. closes the gripper slowly with low force, then opens it again;
  4. prints the pose before and after and the highest speed seen.

Without --move it only runs the checks and prints the plan (dry run).

Safety in this script (the hardware e-stop is always the real stop):
  - a watchdog thread reads the 8 ms state stream and calls StopMotion if the
    tool goes faster than --max-speed mm/s, a collision is reported, or an
    error code appears;
  - the script never switches mode, enables the arm, resets errors or changes
    controller settings: the operator does those on the teach pendant.

Usage (on the RDK X5):
    FR5_IP=<controller ip> python3 fr5_motion_test.py --skip-gripper          # dry run, arm only
    FR5_IP=<controller ip> python3 fr5_motion_test.py --skip-gripper --move   # moves the arm!
    FR5_IP=<controller ip> python3 fr5_motion_test.py --gripper N [--move]   # arm + gripper N
    FR5_IP=<controller ip> python3 fr5_motion_test.py --skip-arm --gripper N [--move]   # gripper only
"""
import argparse
import os
import sys
import threading
import time
import xmlrpc.client

LIFT_MM = 50.0        # straight up, base frame
VEL_PCT = 5.0         # MoveL speed in percent of the controller maximum
# Percent mode is the SDK default. The physical-unit mode (velAccParamMode=1)
# is not used: its documentation is ambiguous about which argument carries the
# mm/s value, and the controller answered it with the undocumented error 182.
# The watchdog measures the real tool speed either way.
GRIP_CLOSE = 0        # gripper position %, 0 = closed
GRIP_OPEN = 100       # 100 = open
GRIP_VEL = 30         # gripper speed %
GRIP_FORCE = 20       # gripper force %
GRIP_TIMEOUT_MS = 5000
MAX_JOINT_STEP_DEG = 20.0  # refuse targets that need a large joint rotation


def fmt(values):
    return "[" + ", ".join(f"{v:8.2f}" for v in values) + "]"


class Watchdog(threading.Thread):
    """Stops the arm if the tool is too fast, collides or reports an error."""

    def __init__(self, robot, ip, max_speed):
        super().__init__(daemon=True)
        self.state = robot.robot_state_pkg
        # own connection, so a stop can be sent while MoveL is blocking
        self.rpc = xmlrpc.client.ServerProxy(f"http://{ip}:20003")
        self.max_speed = max_speed
        self.peak = 0.0
        self.tripped = None
        self.running = True

    def run(self):
        while self.running:
            speed = abs(self.state.actual_TCP_CmpSpeed[0])
            self.peak = max(self.peak, speed)
            reason = None
            if speed > self.max_speed:
                reason = f"tool speed {speed:.1f} mm/s > {self.max_speed} mm/s"
            elif self.state.collisionState == 1:
                reason = "collision reported by the controller"
            elif self.state.main_code != 0:
                reason = f"error code {self.state.main_code}/{self.state.sub_code}"
            if reason and not self.tripped:
                self.tripped = reason
                try:
                    self.rpc.StopMotion()
                except Exception as exc:  # the e-stop remains the real stop
                    reason += f" (StopMotion failed: {exc})"
                print(f"\n!!! WATCHDOG STOP: {reason}", flush=True)
            time.sleep(0.008)

    def stop(self):
        self.running = False


def readiness(robot, check_gripper, gripper=None):
    """Returns a list of (check, ok, detail)."""
    s = robot.robot_state_pkg
    checks = [
        ("automatic mode", s.robot_mode == 0, f"robot_mode={s.robot_mode} (0=auto, 1=manual)"),
        ("arm enabled", s.rbtEnableState != 0, f"rbtEnableState={s.rbtEnableState}"),
        ("no error", s.main_code == 0, f"error={s.main_code}/{s.sub_code}"),
        ("e-stop released", s.EmergencyStop == 0, f"EmergencyStop={s.EmergencyStop}"),
        ("no safety stop", s.safety_stop0_state == 0 and s.safety_stop1_state == 0,
         f"SI0={s.safety_stop0_state} SI1={s.safety_stop1_state}"),
        ("no collision", s.collisionState == 0, f"collisionState={s.collisionState}"),
        ("standing still", s.motion_done == 1 and s.robot_state == 1,
         f"motion_done={s.motion_done} robot_state={s.robot_state} (1=stopped)"),
    ]
    if check_gripper:
        _, grip_cfg = robot.GetGripperConfig()
        # The SDK adds 1 to the gripper number it reads (v2.2.8): the raw value
        # is the number shown on the pendant ("Activate the configured gripper").
        number = grip_cfg[0] - 1 if grip_cfg else None
        bit = (s.gripper_active >> (gripper - 1)) & 1 if gripper else 0
        checks += [
            ("gripper number", number == gripper,
             f"configured on the controller: {number}, requested: {gripper}"),
            ("gripper active", bit == 1, f"gripper_active=0x{s.gripper_active:04x}"),
            ("gripper fault-free", s.gripper_fault == 0, f"gripper_fault={s.gripper_fault}"),
        ]
    return checks


def wait_motion_done(robot, timeout_s):
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        if robot.robot_state_pkg.motion_done == 1:
            return True
        time.sleep(0.05)
    return False


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--ip", default=os.environ.get("FR5_IP"), help="controller IP (or FR5_IP)")
    ap.add_argument("--sdk", default=os.path.expanduser("~/fairino_sdk"))
    ap.add_argument("--move", action="store_true", help="really move the arm")
    ap.add_argument("--skip-gripper", action="store_true", help="only the linear move")
    ap.add_argument("--skip-arm", action="store_true", help="only the gripper close/open")
    ap.add_argument("--gripper", type=int, default=None,
                    help="gripper number as configured on the teach pendant (required for the gripper test)")
    ap.add_argument("--max-speed", type=float, default=60.0,
                    help="watchdog limit for the tool speed in mm/s (default 60)")
    args = ap.parse_args()
    if not args.ip:
        ap.error("give the controller IP with --ip or FR5_IP")
    if not args.skip_gripper and args.gripper is None:
        ap.error("give the pendant's gripper number with --gripper N, or use --skip-gripper")

    sys.path.insert(0, args.sdk)
    from fairino import Robot  # noqa: E402

    robot = Robot.RPC(args.ip)
    time.sleep(1.0)
    s = robot.robot_state_pkg
    try:
        grip_index = args.gripper
        checks = readiness(robot, not args.skip_gripper, args.gripper)
        print("\nReadiness:")
        for name, ok, detail in checks:
            print(f"  [{'OK' if ok else 'NO'}] {name:20s} {detail}")
        tool, user = s.tool, s.user
        _, start = robot.GetActualTCPPose()
        target = list(start)
        target[2] += LIFT_MM
        print(f"\nTool frame {tool}, work-object frame {user}")
        print(f"Start pose  {fmt(start)}")
        print(f"Target pose {fmt(target)}  (+{LIFT_MM:.0f} mm in z)")
        print(f"Speed {VEL_PCT} % of maximum, "
              f"watchdog {args.max_speed} mm/s")
        if not args.skip_gripper:
            print(f"Gripper {grip_index}: close to {GRIP_CLOSE} %, open to {GRIP_OPEN} % "
                  f"(speed {GRIP_VEL} %, force {GRIP_FORCE} %)")

        if not all(ok for _, ok, _ in checks):
            print("\nNot ready: fix the items marked NO on the teach pendant. Nothing was moved.")
            return 2
        err, joints = robot.GetInverseKin(0, target, -1)
        if err != 0:
            print(f"\nNo inverse-kinematics solution for the target (error {err}). Nothing was moved.")
            return 2
        _, now_joints = robot.GetActualJointPosDegree()
        jump = max(abs(a - b) for a, b in zip(joints, now_joints))
        print(f"Joints now    {fmt(now_joints)}")
        print(f"Target joints {fmt(joints)}  (largest change {jump:.1f} deg)")
        if jump > MAX_JOINT_STEP_DEG:
            print(f"\nA joint would turn more than {MAX_JOINT_STEP_DEG} deg for a "
                  f"{LIFT_MM:.0f} mm lift: refusing. Nothing was moved.")
            return 2
        if not args.move:
            print("\nDry run: all checks passed. Run again with --move to move the arm.")
            return 0

        print("\nMOVING IN 5 s. Operator at the emergency stop, nobody near the arm.")
        for i in range(5, 0, -1):
            print(f"  {i} ...", flush=True)
            time.sleep(1)

        dog = Watchdog(robot, args.ip, args.max_speed)
        dog.start()
        try:
            for label, pose in (() if args.skip_arm else (("up", target), ("back", start))):
                print(f"MoveL {label} ...", flush=True)
                t0 = time.time()
                err = robot.MoveL(pose, tool, user, vel=VEL_PCT, blendR=-1.0)
                done = wait_motion_done(robot, 15)
                _, now = robot.GetActualTCPPose()
                dz = now[2] - start[2]
                print(f"  error {err}, done {done}, {time.time() - t0:.1f} s, "
                      f"pose {fmt(now)}, z offset {dz:+.2f} mm")
                if err != 0 or dog.tripped or not done:
                    print("Stopping the test.")
                    return 1

            if not args.skip_gripper:
                for label, pos in (("close", GRIP_CLOSE), ("open", GRIP_OPEN)):
                    print(f"Gripper {label} ...", flush=True)
                    err = robot.MoveGripper(grip_index, pos, GRIP_VEL, GRIP_FORCE,
                                            GRIP_TIMEOUT_MS, 0, 0, 0, 0, 0)
                    # MoveGripper returns before the fingers arrive, and the
                    # position feedback lags: wait for the reported position
                    t0 = time.time()
                    while (abs(s.gripper_position - pos) > 2
                           and time.time() - t0 < GRIP_TIMEOUT_MS / 1000):
                        time.sleep(0.05)
                    print(f"  reached after {time.time() - t0:.1f} s")
                    _, done = robot.GetGripperMotionDone()
                    print(f"  error {err}, motion done {done}, "
                          f"position {s.gripper_position} %, fault {s.gripper_fault}")
                    if err != 0 or dog.tripped:
                        print("Stopping the test.")
                        return 1
        finally:
            dog.stop()
            print(f"\nHighest tool speed seen: {dog.peak:.1f} mm/s")
            if dog.tripped:
                print(f"Watchdog stop: {dog.tripped}")
        _, end = robot.GetActualTCPPose()
        print(f"End pose    {fmt(end)}")
        print("Position error after return: "
              + ", ".join(f"{a - b:+.2f}" for a, b in zip(end[:3], start[:3])) + " mm")
        return 0
    finally:
        robot.CloseRPC()


if __name__ == "__main__":
    sys.exit(main())
