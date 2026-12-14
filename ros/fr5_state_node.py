#!/usr/bin/env python3
"""ROS 2 node that reads the Fairino FR5 state (read only) and publishes the flange pose.

/fr5/state         std_msgs/String, JSON:
                     flange_pose, tcp_pose  [x, y, z, rx, ry, rz] in mm and deg
                     joints_deg, tool, wobj, error [main, sub], motion_done,
                     tcp_speed_mm_s
                     still        motion done, slower than 2 mm/s, pose unchanged
                     still_since_ns  ROS time when the arm came to rest (0 while moving)
                     fresh        the controller's state stream is updating
                     stamp_ns     ROS time of this reading
/fr5/flange_pose   geometry_msgs/PoseStamped, frame "fr5_base", metres and quaternion
/fr5/joint_states  sensor_msgs/JointState, radians

READ ONLY: the node uses the SDK's state stream (opened by Robot.RPC) and sends
no motion, gripper, mode, enable, error-reset or configuration command.

State stream: the SDK by default asks the controller for 73 fields every 8 ms
and decodes each packet in Python, which took a full A55 core. Before
connecting, the node asks (SDK SetRobotRealtimeStateConfig, the stream
subscription of this client, not a robot setting) for the 23 fields it uses
every stream_period_ms (40). The controller serves the stream to one client
at a time: while this node runs, other tools (capture_calib.py,
fr5_read_state.py) get no live state.

Also in /fr5/state: emergency_stop, safety_stop [SI0, SI1], robot_mode and
enabled, for the safety supervisor; gripper (the gripper the controller drives):
position_pct (0-100), motion_done (0 moving, 1 done, 2 done and holding an
object), fault (0 none, 1 RS485 timeout, 2 command error, 3 object dropped),
active; speed_scale {auto, manual}: the pendant's global speed as a fraction
(0.1 = 10 %), which scales every move's speed (2026-12-14: auto 0.1, so a
20 % MoveL ran at about 10 mm/s).

The SDK's stream can stop updating after a controller alarm (seen during the
camera calibration: a fresh connection showed the error cleared, the old one
kept the error). The node watches the controller clock in every packet: when
it stops, `fresh` turns false at once, and after 3 s the node exits; the launch
file restarts it. A new process rather than a new connection in the same one:
SDK connections that fail leave threads behind that keep retrying (seen: 29
threads and a full CPU core after the route to the controller was lost).
Before connecting, the node checks that the controller answers at all (TCP,
1 s) and creates no SDK connection while it does not.

Parameters: ip (default: environment FR5_IP; the controller IP is never
stored in the repository), sdk (~/fairino_sdk), scripts_dir (../scripts,
for capture_survey.arm_snapshot), rate_hz (20), stream_period_ms (40),
frame_id (fr5_base).
"""
import json
import math
import os
import signal
import socket
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

HERE = os.path.dirname(os.path.abspath(__file__))
STALE_S = 0.5           # state older than this is not fresh
RESTART_S = 3.0         # exit (the launch restarts the node) when the clock stopped this long
XMLRPC_PORT = 20003     # controller port checked before connecting
STREAM_STATES = ("MainCode", "SubCode", "RobotMode", "JointCurPos", "ToolCurPos", "FlangeCurPos",
                 "ActualTCPCmpSpeed", "Tool", "User", "EmergencyStop", "MotionDone",
                 "SafetyStop0State", "SafetyStop1State", "RbtEnableState", "RobotTime",
                 "ToolCoord", "WobjCoord",
                 "GripperPosition", "GripperMotiondone", "GripperFault", "GripperActive",
                 "SpeedScaleAuto", "SpeedScaleManual")
# The reported TCP speed is noisy while the arm stands still (30 s at rest,
# 2026-12-11: median 0.22, max 0.77 mm/s, while the flange pose stayed within
# 0.005 mm); 0.5 mm/s made "still" drop ~once a second. Slow drift is caught by
# the pose check (moved more than STILL_MOVE_MM / STILL_TURN_DEG since rest).
STILL_SPEED_MM_S = 2.0
STILL_MOVE_MM, STILL_TURN_DEG = 0.2, 0.1


def quaternion_rpy(rx, ry, rz):
    """Quaternion (x, y, z, w) of R = Rz(rz) Ry(ry) Rx(rx), angles in degrees:
    the FR5's reading of its pose angles (verified in the camera calibration)."""
    hx, hy, hz = (math.radians(a) / 2 for a in (rx, ry, rz))
    cx, sx, cy, sy, cz, sz = (math.cos(hx), math.sin(hx), math.cos(hy), math.sin(hy),
                              math.cos(hz), math.sin(hz))
    return (sx * cy * cz - cx * sy * sz, cx * sy * cz + sx * cy * sz,
            cx * cy * sz - sx * sy * cz, cx * cy * cz + sx * sy * sz)


def moved(a, b):
    dt = math.dist(a[:3], b[:3])
    dr = max(abs((x - y + 180.0) % 360.0 - 180.0) for x, y in zip(a[3:], b[3:]))
    return dt > STILL_MOVE_MM or dr > STILL_TURN_DEG


class Fr5State(Node):
    def __init__(self):
        super().__init__("fr5_state")
        for name, default in (("ip", os.environ.get("FR5_IP", "")),
                              ("sdk", os.path.expanduser("~/fairino_sdk")),
                              ("scripts_dir", os.path.join(os.path.dirname(HERE), "scripts")),
                              ("rate_hz", 20.0), ("stream_period_ms", 40),
                              ("frame_id", "fr5_base")):
            self.declare_parameter(name, default)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.ip, self.frame_id = p("ip"), p("frame_id")
        if not self.ip:
            raise SystemExit("fr5_state: give the controller IP (parameter ip or FR5_IP)")
        sys.path.insert(0, p("sdk"))
        sys.path.insert(0, p("scripts_dir"))
        from fairino import Robot
        from capture_survey import arm_snapshot
        self.Robot, self.arm_snapshot = Robot, arm_snapshot
        rc = Robot.SetRobotRealtimeStateConfig(
            [getattr(Robot.RobotState, n) for n in STREAM_STATES], int(p("stream_period_ms")))
        if rc != 0:
            raise SystemExit("fr5_state: state stream configuration refused (%s)" % rc)
        self.robot, self.next_try = None, 0.0
        self.clock, self.clock_at = None, time.monotonic()
        self.ref, self.still_since = None, 0
        self.pub_state = self.create_publisher(String, "/fr5/state", 10)
        self.pub_pose = self.create_publisher(PoseStamped, "/fr5/flange_pose", 10)
        self.pub_joints = self.create_publisher(JointState, "/fr5/joint_states", 10)
        self.create_timer(1.0 / p("rate_hz"), self.tick)
        self.get_logger().info("READ ONLY: publishing /fr5/state, /fr5/flange_pose, "
                               "/fr5/joint_states at %.0f Hz" % p("rate_hz"))

    def reachable(self):
        try:
            socket.create_connection((self.ip, XMLRPC_PORT), timeout=1.0).close()
            return True
        except OSError:
            return False

    def connect(self):
        """One SDK connection per process; returns False if the controller
        does not answer (then no SDK objects are created)."""
        if not self.reachable():
            self.get_logger().error(
                "cannot reach the controller: check the board's network route to it "
                "(scripts/arm_route.sh; a temporary address/route on eth0 is lost when "
                "the link drops). Trying again in 5 s", throttle_duration_sec=30.0)
            return False
        self.robot = self.Robot.RPC(self.ip)
        time.sleep(1.0)                      # let the state stream deliver packets
        self.clock, self.clock_at = None, time.monotonic()
        return True

    def tick(self):
        now = time.monotonic()
        if self.robot is None:
            if now >= self.next_try and not self.connect():
                self.next_try = now + 5.0
            return
        if now - self.clock_at > RESTART_S:
            self.get_logger().error("arm state not updating for %.0f s: exiting, the launch "
                                    "file restarts the node" % RESTART_S)
            raise SystemExit(1)
        s = self.arm_snapshot(self.robot)
        if s["robot_time_ms"] != self.clock:
            self.clock, self.clock_at = s["robot_time_ms"], now
        fresh = now - self.clock_at < STALE_S
        stamp = self.get_clock().now()
        pose = s["flange_pose"]
        still = fresh and s["motion_done"] == 1 and abs(s["tcp_speed_mm_s"]) < STILL_SPEED_MM_S
        if self.ref is None or moved(pose, self.ref) or not still:
            self.ref, self.still_since = pose, 0
        if still and self.still_since == 0:
            self.still_since = stamp.nanoseconds
        pkg = self.robot.robot_state_pkg
        s.update({"still": bool(still and self.still_since), "still_since_ns": self.still_since,
                  "fresh": fresh, "stamp_ns": stamp.nanoseconds,
                  "emergency_stop": int(pkg.EmergencyStop),
                  "safety_stop": [int(pkg.safety_stop0_state), int(pkg.safety_stop1_state)],
                  "robot_mode": int(pkg.robot_mode), "enabled": int(pkg.rbtEnableState),
                  "gripper": {"position_pct": int(pkg.gripper_position),
                              "motion_done": int(pkg.gripper_motiondone),
                              "fault": int(pkg.gripper_fault), "active": int(pkg.gripper_active)},
                  "speed_scale": {"auto": round(float(pkg.speedScaleAuto), 3),
                                  "manual": round(float(pkg.speedScaleManual), 3)}})
        s.pop("time", None)
        self.pub_state.publish(String(data=json.dumps(s)))

        msg = PoseStamped()
        msg.header.stamp, msg.header.frame_id = stamp.to_msg(), self.frame_id
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = (v / 1000.0 for v in pose[:3])
        q = quaternion_rpy(*pose[3:6])
        (msg.pose.orientation.x, msg.pose.orientation.y,
         msg.pose.orientation.z, msg.pose.orientation.w) = q
        self.pub_pose.publish(msg)

        js = JointState()
        js.header.stamp = msg.header.stamp
        js.name = ["j%d" % i for i in range(1, 7)]
        js.position = [math.radians(v) for v in s["joints_deg"]]
        self.pub_joints.publish(js)

    def close(self):
        if self.robot is not None:
            try:
                self.robot.CloseRPC()
            except Exception:  # noqa: BLE001
                pass


def _interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    rclpy.init()
    signal.signal(signal.SIGINT, _interrupt)
    signal.signal(signal.SIGTERM, _interrupt)
    node = Fr5State()
    code = 0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    except SystemExit as e:
        code = e.code or 0
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
    # leave even if SDK threads hang (they are not daemon threads)
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)


if __name__ == "__main__":
    main()
