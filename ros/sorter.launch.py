# Desk sorter perception, dry run: camera -> segmenter (BPU + CPU) -> sorter, plus the arm pose.
#
#   source /opt/tros/humble/setup.bash
#   FR5_IP=<controller ip> ros2 launch ~/dreamkeeper/ros/sorter.launch.py
#   ros2 launch ~/dreamkeeper/ros/sorter.launch.py arm:=false      # camera only, no positions
#   ros2 launch ~/dreamkeeper/ros/sorter.launch.py model:=$HOME/models/sorter_v3.bin conf:=0.5
#   scripts/stop_sorter.sh          # stop a launch running in the background
#
# Nodes and topics:
#   imx708_cam (/dev/video8, 1920x1080 NV12) -> /image_yolo   640x640 nv12, letterboxed, stamped
#                                                               when the frame was dequeued
#   segmenter  (BPU: model, CPU worker: decode) -> /perception/detections  ai_msgs/PerceptionTargets
#              browser view with outlines at http://<board-ip>:<view_port>/
#   fr5_state  (READ ONLY, controller IP from FR5_IP) -> /fr5/state (JSON), /fr5/flange_pose,
#              /fr5/joint_states
#   sorter     (tracks, bins, positions on the table with config/ calibration, next object)
#              -> /sorter/objects, /sorter/status (JSON)
#   voice      (voice:=true): USB microphone -> Vosk, command words only (CPU, offline)
#              -> /voice/command
#   speaker    (speaker:=true): /pick_run/event, /fr5/state -> speech clips on the
#              Bluetooth speaker; /speaker/talking (the voice node ignores all but
#              "stop" while it is true)
#   fr5_bridge (DRY RUN, bridge:=true) -> /fr5_bridge/plan (JSON): pick-and-place steps for the
#              next object, checked (work cell, heights, speeds; IK with the controller)
# A dry run: no node here sends anything to the arm; fr5_state only reads it, fr5_bridge only
# asks the controller to compute kinematics.
#
# Only one program may open /dev/video8: stop other camera users first.
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

HERE = os.path.dirname(os.path.abspath(__file__))


def _node(script, *params, condition=None, respawn=False):
    cmd = ["python3", os.path.join(HERE, script), "--ros-args"]
    for name, value in params:
        cmd += ["-p", [name + ":=", value]]
    return ExecuteProcess(name=script[:-3], cmd=cmd, output="screen", condition=condition,
                          respawn=respawn, respawn_delay=3.0)


def generate_launch_description():
    arg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("model", default_value=os.path.expanduser("~/models/sorter_v3.bin")),
        DeclareLaunchArgument("conf", default_value="0.5"),
        DeclareLaunchArgument("width", default_value="1920"),
        DeclareLaunchArgument("height", default_value="1080"),
        DeclareLaunchArgument("view_port", default_value="8080", description="0 = no browser view"),
        DeclareLaunchArgument("arm", default_value="true",
                              description="read the arm pose (fr5_state, read only; needs FR5_IP)"),
        DeclareLaunchArgument("heights_mm", default_value="cup:95,banana:35,rpi_case:63,"
                              "rdkx5_case:70,ruler:34",
                              description="top of each class above the table (mm); dark cups: "
                              "sorter parameter cup_dark_height_mm"),
        DeclareLaunchArgument("max_width_mm", default_value="rpi_case:45,rdkx5_case:45,ruler:28",
                              description="widest footprint (mm) per class that still means "
                              "standing / lying the graspable way"),
        DeclareLaunchArgument("enhance", default_value="false",
                              description="camera: stretch brightness and boost colour of "
                              "the model's picture (for flat, glary light)"),
        DeclareLaunchArgument("bridge", default_value="true",
                              description="arm bridge, DRY RUN: plans and checks the "
                              "pick-and-place steps, sends nothing to the arm"),
        DeclareLaunchArgument("voice", default_value="false",
                              description="voice commands: USB microphone, Vosk with the words of "
                              "config/voice.json -> /voice/command"),
        DeclareLaunchArgument("mic", default_value="plughw:CARD=Device,DEV=0",
                              description="ALSA capture device of the microphone"),
        DeclareLaunchArgument("speaker", default_value="false",
                              description="the robot's voice: Bluetooth speaker (paired and "
                              "trusted), clips from sounds/ (scripts/make_speech.py)"),
        DeclareLaunchArgument("speaker_mac", default_value="70:99:1C:9E:48:71"),
        DeclareLaunchArgument("speaker_volume", default_value="35",
                              description="speaker volume in percent, set at every connect"),

        _node("imx708_cam_node.py", ("width", arg("width")), ("height", arg("height")),
              ("topic", "/image_raw"), ("yolo_topic", "/image_yolo"), ("yolo_size", "640"),
              ("enhance", arg("enhance"))),
        _node("segmenter_node.py", ("model", arg("model")), ("conf", arg("conf")),
              ("camera_width", arg("width")), ("camera_height", arg("height")),
              ("view_port", arg("view_port"))),
        # restarted when it exits: it does so when the arm state stops updating
        _node("fr5_state_node.py", condition=IfCondition(arg("arm")), respawn=True),
        _node("sorter_node.py", ("image_width", arg("width")), ("image_height", arg("height")),
              ("heights_mm", arg("heights_mm")), ("max_width_mm", arg("max_width_mm"))),
        _node("fr5_bridge_node.py", condition=IfCondition(arg("bridge"))),
        _node("voice_node.py", ("mic", arg("mic")), condition=IfCondition(arg("voice")),
              respawn=True),
        _node("speaker_node.py", ("mac", arg("speaker_mac")), ("volume_pct", arg("speaker_volume")),
              condition=IfCondition(arg("speaker")), respawn=True),
    ])
