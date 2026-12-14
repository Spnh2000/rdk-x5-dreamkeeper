# RViz view of the desk sorter, on the laptop: the FR5 (Fairino's model, moving
# with the real arm), the gripper and the calibrated camera with its view cone, the
# table, bins and work-cell box, the detected objects coloured by bin, grasp
# fingers, the bridge's planned path, and the camera picture with outlines.
#
#   scripts/fetch_fr5_model.sh                 # once: Fairino's FR5 URDF + meshes
#   viz/run_viz.sh                             # sets the network profile, then this launch
#   ros2 launch viz/view.launch.py model_dir:=... rviz:=false
#
# The board runs sorter.launch.py (it publishes /fr5/joint_states, /fr5/state,
# /sorter/status, /fr5_bridge/plan and /sorter/view).
#
# Frames: Fairino's chain ends in wrist3_link, 100 mm before the flange face along
# the tool axis, in the controller's flange orientation (checked 2026-12-14: the
# model's position for the arm's joints was 2.2, 0.6, 100.0 mm from the reported
# flange pose, rotation identical). Added here: flange (+100 mm), gripper body,
# two fingers (prismatic, set from the gripper position), tcp (flange + 128.6 mm)
# and camera (config/hand_eye_fr5.json, OpenCV axes: z forward).
import json
import math
import os

import numpy as np
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
TCP_MM, JAW_DEG = 128.6, -45.0          # as in scripts/grasp_plan.py
BODY_MM, FINGER_MM = (50.0, 35.0, 85.0), (5.0, 20.0, 30.0)


def rpy_of(R):
    """URDF rpy (R = Rz(y) Ry(p) Rx(r))."""
    return (math.atan2(R[2, 1], R[2, 2]), math.asin(max(-1.0, min(1.0, -R[2, 0]))),
            math.atan2(R[1, 0], R[0, 0]))


def robot_description(model_dir):
    path = os.path.join(model_dir, "urdf", "fairino5_v6.urdf")
    if not os.path.exists(path):
        raise RuntimeError("no FR5 model in %s: run scripts/fetch_fr5_model.sh" % model_dir)
    with open(path) as f:
        urdf = f.read().replace("package://fairino_description/", "file://%s/" % model_dir)
    with open(os.path.join(REPO, "config", "hand_eye_fr5.json")) as f:
        X = np.array(json.load(f)["T_flange_camera"], float)
    cx, cy, cz = X[:3, 3] / 1000.0
    cr, cp, cyaw = rpy_of(X[:3, :3])
    jaw = math.radians(JAW_DEG)
    bx, by, bz = (v / 1000.0 for v in BODY_MM)
    ft, fw, fl = (v / 1000.0 for v in FINGER_MM)
    tcp = TCP_MM / 1000.0

    def mat(rgba):
        return '<material name="m%s"><color rgba="%s"/></material>' % (
            abs(hash(rgba)) % 10000, rgba)

    extra = """
  <link name="flange"/>
  <joint name="flange_joint" type="fixed">
    <parent link="wrist3_link"/><child link="flange"/><origin xyz="0 0 0.1" rpy="0 0 0"/>
  </joint>
  <link name="gripper">
    <visual><origin xyz="0 0 {bz2}" rpy="0 0 {jaw}"/><geometry><box size="{bx} {by} {bz}"/></geometry>
      {grey}</visual>
  </link>
  <joint name="gripper_joint" type="fixed">
    <parent link="flange"/><child link="gripper"/><origin xyz="0 0 0" rpy="0 0 0"/>
  </joint>
  <link name="jaws"/>
  <joint name="jaws_joint" type="fixed">
    <parent link="flange"/><child link="jaws"/><origin xyz="0 0 {fz}" rpy="0 0 {jaw}"/>
  </joint>
  <link name="finger_left_link">
    <visual><geometry><box size="{ft} {fw} {fl}"/></geometry>{white}</visual>
  </link>
  <joint name="finger_left" type="prismatic">
    <parent link="jaws"/><child link="finger_left_link"/><origin xyz="0 0 0" rpy="0 0 0"/>
    <axis xyz="1 0 0"/><limit lower="0" upper="0.03" effort="1" velocity="1"/>
  </joint>
  <link name="finger_right_link">
    <visual><geometry><box size="{ft} {fw} {fl}"/></geometry>{white}</visual>
  </link>
  <joint name="finger_right" type="prismatic">
    <parent link="jaws"/><child link="finger_right_link"/><origin xyz="0 0 0" rpy="0 0 0"/>
    <axis xyz="-1 0 0"/><limit lower="0" upper="0.03" effort="1" velocity="1"/>
  </joint>
  <link name="tcp"/>
  <joint name="tcp_joint" type="fixed">
    <parent link="flange"/><child link="tcp"/><origin xyz="0 0 {tcp}" rpy="0 0 0"/>
  </joint>
  <link name="camera">
    <visual><geometry><box size="0.025 0.025 0.02"/></geometry>{orange}</visual>
  </link>
  <joint name="camera_joint" type="fixed">
    <parent link="flange"/><child link="camera"/>
    <origin xyz="{cx} {cy} {cz}" rpy="{cr} {cp} {cyaw}"/>
  </joint>
</robot>""".format(bz2=bz / 2, jaw=jaw, bx=bx, by=by, bz=bz, fz=tcp - fl / 2, ft=ft, fw=fw,
                   fl=fl, tcp=tcp, cx=cx, cy=cy, cz=cz, cr=cr, cp=cp, cyaw=cyaw,
                   grey=mat("0.3 0.3 0.32 1"), white=mat("0.9 0.9 0.9 1"),
                   orange=mat("1.0 0.55 0.0 1"))
    return urdf.replace("</robot>", extra, 1) if urdf.rstrip().endswith("</robot>") else \
        urdf[:urdf.rindex("</robot>")] + extra


def nodes(context):
    model_dir = os.path.expanduser(LaunchConfiguration("model_dir").perform(context))
    return [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description(model_dir)}],
             remappings=[("joint_states", "/viz/joint_states")]),
        ExecuteProcess(cmd=["python3", os.path.join(REPO, "ros", "viz_markers.py")],
                       output="screen"),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", os.path.join(HERE, "dreamkeeper.rviz")],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("model_dir",
                              default_value="~/.cache/dreamkeeper/fairino_description"),
        DeclareLaunchArgument("rviz", default_value="true"),
        OpaqueFunction(function=nodes),
    ])
