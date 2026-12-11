# Desk sorter perception, dry run: camera -> segmenter (BPU + CPU) -> sorter.
#
#   source /opt/tros/humble/setup.bash
#   ros2 launch ~/dreamkeeper/ros/sorter.launch.py
#   ros2 launch ~/dreamkeeper/ros/sorter.launch.py model:=$HOME/models/sorter_v3.bin conf:=0.5
#   scripts/stop_sorter.sh          # stop a launch running in the background
#
# Nodes and topics:
#   imx708_cam (/dev/video8, 1920x1080 NV12) -> /image_yolo   640x640 nv12, letterboxed, stamped
#                                                               when the frame was dequeued
#   segmenter  (BPU: model, CPU worker: decode) -> /perception/detections  ai_msgs/PerceptionTargets
#              browser view with outlines at http://<board-ip>:<view_port>/
#   sorter     (tracks, bins, next object)     -> /sorter/objects, /sorter/status (JSON)
# The sorter is a dry run: no node here talks to the arm.
#
# Only one program may open /dev/video8: stop other camera users first.
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration

HERE = os.path.dirname(os.path.abspath(__file__))


def _node(script, *params):
    cmd = ["python3", os.path.join(HERE, script), "--ros-args"]
    for name, value in params:
        cmd += ["-p", [name + ":=", value]]
    return ExecuteProcess(name=script[:-3], cmd=cmd, output="screen")


def generate_launch_description():
    arg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("model", default_value=os.path.expanduser("~/models/sorter_v3.bin")),
        DeclareLaunchArgument("conf", default_value="0.5"),
        DeclareLaunchArgument("width", default_value="1920"),
        DeclareLaunchArgument("height", default_value="1080"),
        DeclareLaunchArgument("view_port", default_value="8080", description="0 = no browser view"),

        _node("imx708_cam_node.py", ("width", arg("width")), ("height", arg("height")),
              ("topic", "/image_raw"), ("yolo_topic", "/image_yolo"), ("yolo_size", "640")),
        _node("segmenter_node.py", ("model", arg("model")), ("conf", arg("conf")),
              ("camera_width", arg("width")), ("camera_height", arg("height")),
              ("view_port", arg("view_port"))),
        _node("sorter_node.py", ("image_width", arg("width")), ("image_height", arg("height"))),
    ])
