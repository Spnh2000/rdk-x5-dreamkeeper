# RViz view of the sorter

On the laptop, next to the running board pipeline (`ros/sorter.launch.py`):

```bash
scripts/fetch_fr5_model.sh     # once: Fairino's FR5 model (URDF + meshes) to ~/.cache/dreamkeeper
viz/run_viz.sh                 # RViz with the robot, markers and the camera picture
```

The view only reads; nothing in it talks to the arm.

## What it shows

| display | from |
|---|---|
| FR5, moving with the real arm | Fairino's FR5 model (`fairino_description`, fetched by `scripts/fetch_fr5_model.sh`, not copied into this repo); joints from `/fr5/joint_states` |
| flange, gripper body, fingers opening and closing, fingertip frame (`tcp`) | added to the model in `viz/view.launch.py`; fingers from the gripper position in `/fr5/state` |
| camera, with its view cone 333 mm deep | the hand-eye calibration (`config/hand_eye_fr5.json`) and the lens calibration |
| table, work-cell box, bins A-D with their 150 mm walls | `config/workcell.json` |
| objects as boxes / cylinders at their measured or class height, coloured by bin (faint: not graspable), with a label (class, bin, height and where it came from, why not graspable) | `/sorter/status` |
| the planned grasp's two fingers | `/sorter/status` |
| the bridge's planned fingertip path (cyan: all checks pass, red: not) with step names | `/fr5_bridge/plan` |
| the camera picture with the detection outlines | `/sorter/view/compressed` from the board, decoded on the laptop |

## How it is put together

- `ros/viz_markers.py` (on the laptop): markers on `/viz/markers`; the arm's
  joints plus the two finger joints on `/viz/joint_states`, re-stamped with the
  laptop's clock (the board's clock says 2000, which would leave markers in the
  robot's frames without a transform); the board's JPEG decoded to `/viz/camera`.
- `robot_state_publisher` (on the laptop) with Fairino's FR5 model plus the
  flange, gripper, fingers, `tcp` and `camera`.
- `viz/dreamkeeper.rviz`: the RViz layout.
- On the board the segmenter publishes the browser view's JPEG (960 x 540,
  about 3 per second). A raw 640 x 360 image instead cost the decode process
  enough to reach only 1.4 per second.

The model's frames were checked against the controller: for the arm's joints,
Fairino's chain ends in `wrist3_link` 100 mm before the flange face along the
tool axis, in the controller's flange orientation; with that 100 mm the model's
flange was within 1 mm of the reported flange pose and its orientation
identical (home pose: -179.4°, 1.2°, 44.6°).

## Network

The laptop has two networks (Wi-Fi and the cable to the board). ROS 2 found
the board's topics but received no data until DDS on the laptop was limited to
its address on the board's network; `viz/run_viz.sh` does that with a
temporary Fast DDS profile (`LAPTOP_IP`, default: the laptop's address in
192.168.127.0/24).

Started from VS Code installed as a snap, RViz inherits the snap's GTK/GIO
paths and exits at once ("Settings schema ... does not contain a key named
'antialiasing'"); `viz/run_viz.sh` drops those variables.
