# Architecture: Vision-Guided Desk Sorter

**Stage 2 (Build), Challenge 2.** Companion documents: [PROPOSAL.md](PROPOSAL.md),
[ENGINEERING_PLAN.md](ENGINEERING_PLAN.md), [../../ROADMAP.md](../../ROADMAP.md).

The RDK X5 is the robot's **eyes and brain**: it runs the camera, the AI
models and all decisions. The Fairino FR5 controller is the **muscle**: it
plans and executes every motion and drives the gripper. The two talk over
Ethernet through the controller's SDK interfaces (state stream and XML-RPC).

Sections 1 and 4 show the system **as built in Stage 3** (state of
2026-12-17). Sections 2, 3 and 5 are the Stage 2 plan; section 6 lists what
changed between the plan and the build.

## 1. Data flow: sensors → AI → decision → actuators

```mermaid
flowchart LR
  subgraph SENS["Sensors"]
    CAM["IMX708 camera<br/>on the wrist"]
    MIC["USB microphone"]
    ARMFB["FR5 joint encoders"]
    GRIPFB["EPG40-050<br/>finger position"]
  end
  subgraph X5["RDK X5 (on the arm)"]
    ISP["ISP + VSE<br/>(hardware)"]
    CAMN["imx708_cam<br/>NV12 1920x1080 → 640x640<br/>letterbox (CPU)"]
    SEG["segmenter<br/>sorter_v3 on the BPU<br/>+ mask decoding (CPU)"]
    VOICE["voice<br/>Vosk command words,<br/>offline (CPU)"]
    STATE["fr5_state<br/>arm state, read only (CPU)"]
    SORT["sorter<br/>tracking, position in mm,<br/>bin, grasp (CPU)"]
    BR["fr5_bridge<br/>pick plan, checks, IK<br/>sends no motion (CPU)"]
    RUN["pick_run.py<br/>sorting loop + watchdog<br/>(runs from power-on,<br/>moves only on a voice command)"]
    SPK["speaker<br/>says what the robot does"]
  end
  subgraph ARM["Fairino FR5"]
    CTRL["FR5 controller v3.9.8<br/>motion, IK, collision detection"]
    ROBOT["6-axis arm"]
    GRIP["Jodell EPG40-050<br/>gripper"]
  end
  BT["JBL GO 2<br/>Bluetooth speaker"]
  subgraph PC["Laptop (optional)"]
    VIEW["browser<br/>live view with outlines"]
    RVIZ["RViz<br/>arm, objects, planned path"]
  end
  CAM -- "MIPI CSI-2" --> ISP --> CAMN
  CAMN -- "/image_yolo" --> SEG
  SEG -- "classes, outlines" --> SORT
  MIC -- "USB audio, 16 kHz" --> VOICE
  VOICE -- "start / stop / class word" --> RUN
  ARMFB --> CTRL
  GRIPFB --> CTRL
  CTRL -- "state stream (SDK, 40 ms):<br/>pose, joints, gripper, errors" --> STATE
  STATE -- "arm pose, at rest?" --> SORT
  SORT -- "objects in mm, grasps" --> BR
  BR -- "IK, FK (read only)" --> CTRL
  BR -- "checked plan" --> RUN
  STATE -- "arm + gripper state" --> RUN
  RUN -- "MoveL, MoveGripper, StopMotion<br/>(XML-RPC)" --> CTRL
  RUN -- "what it does" --> SPK
  SPK -- "talking: ignore all but stop" --> VOICE
  SPK -- "Bluetooth A2DP" --> BT
  CTRL --> ROBOT
  CTRL -- "Modbus RTU" --> GRIP
  SEG -. "MJPEG over HTTP" .-> VIEW
  X5 -. "ROS 2 topics" .-> RVIZ
```

The RDK X5 never talks to the motors, encoders or gripper directly: every
command and every piece of arm and gripper state passes through the FR5
controller. There are two connections. The SDK's state stream is read only
by `fr5_state`, because the controller serves it to one client at a time.
The controller's XML-RPC interface takes read-only kinematics requests from
`fr5_bridge`, and motion, gripper and stop commands only from `pick_run.py`.

**Measured in Stage 3:** sorter_v3 (YOLOv8n-seg trained on this project's
own top-down photos) runs in 6.0 ms on the BPU (166 fps in D-Robotics'
`hrt_model_exec perf`). In the live pipeline at 1920x1080 every camera frame
is processed (24 to 27 fps), about 33 ms from camera to detections, with the
BPU busy 20 % ([benchmarks.md](../stage3/benchmarks.md),
[sorter-node.md](../stage3/sorter-node.md)). The camera calibration places
points on the table with 0.46 mm mean error on held-out views
([camera-calibration.md](../stage3/camera-calibration.md)). The first
pick-and-place (the RDK X5 case into bin C) ran on 2026-12-14
([arm-bridge.md](../stage3/arm-bridge.md)); since 2026-12-15 the robot sorts
the whole table on a spoken "start" and says what it is doing
([speaker.md](../stage3/speaker.md)).

**One pick in this flow:**

1. The arm rests at the taught **home** pose, which is the survey view.
   The sorter tracks the segmenter's objects; an object counts once it was
   seen in 8 of the last 10 frames and moved less than 15 px.
2. The sorter turns each object's outline into a position on the table in
   the arm's base frame (mm), from the camera calibration, the flange pose
   from `fr5_state` and the object's height. It assigns the bin, checks the
   width the gripper would have to take, and plans a grasp
   (`scripts/grasp_plan.py`).
3. `fr5_bridge` turns the next object into the steps of one pick-and-place
   (`scripts/pick_plan.py`) and checks them: work-cell box, fingertips
   above the table, speed, and the controller's IK for every sampled pose.
4. The operator, at the e-stop, says "start" (or a class word such as
   "cup"). `pick_run.py`, started at power-on and waiting for a command,
   runs the steps one by one: look (camera straight above the object),
   replan from that closer view, open, above, down, close (holding check),
   lift, to bin, release, home. A watchdog on `/fr5/state` stops the arm on
   an error, a stale state, too much speed, leaving the planned path, or
   coming too close to the table. Then it looks again from home (and from a
   second view) and picks the next object, until nothing pickable is left.
   "stop" pauses the arm at once; the speaker says what happens.

## 2. Modules

*Stage 2 plan; for the modules as built see sections 4 and 6.*

| Module | Runs on | Inputs | Outputs | Rate | Failure modes → handling |
|--------|---------|--------|---------|------|--------------------------|
| **IMX708 driver + cam-service** (Stage 1) | kernel, ISP, VSE | sensor over MIPI CSI-2; control over I2C | NV12 frames on `/dev/video8` | 56 fps | sensor holds I2C bus → stream stops; documented power-cycle recovery. A second program opening `/dev/video8` stops the stream → only the camera node opens it |
| **imx708_cam** (Stage 1) | CPU, 1 core | `/dev/video8` (960x544 from the VSE) | `/image_yolo` (640x640, letterboxed on the CPU), `/image_raw` (960x544) | 56 fps (configurable) | no frame for 2 s → node exits with an error; the sorter pauses and the web UI shows "camera lost" |
| **segmenter** | **BPU** + CPU post-processing | `/image_yolo` | `/perception/detections`: class, box, mask, confidence | 30–56 Hz | model or BPU error → node restarts; stale results (time stamp too old) are ignored by the tracker |
| **tracker** | CPU | detections | `/perception/tracks`: stable IDs, smoothed masks | same as detections | object lost for > 0.5 s → track dropped; flickering class → majority vote over the track |
| **localizer** | CPU | tracks, `/fr5/state`, calibration files | `/sorter/objects`: class, position (x, y), angle, width in the robot base frame | 10 Hz | arm moving while the image was taken → measurement discarded; object outside the table area or grasp point wider than 28 mm (gripper opens 30 mm) → marked "not graspable" |
| **sorter** | CPU | objects, arm and gripper state, UI commands | move and gripper requests, `/sorter/status` | event-driven, 2 Hz status | grasp failed (fingers fully closed) → one retry, then skip; object vanished during approach → back to survey; any error → pause and go to the safe pose |
| **safety supervisor** | CPU | every move request, `/fr5/state`, heartbeat | approved requests, `/safety/stop` | per request; 10 Hz heartbeat | target outside the workspace box, below the table height or faster than 250 mm/s → request rejected; heartbeat lost or controller error → stop the arm |
| **fr5_bridge** | CPU | approved requests | `/fr5/state`, `/gripper/state`, action and service results | 20 Hz state | network loss or SDK error → stop command, state "error", reconnect; the controller's own collision detection and e-stop act independently of the RDK X5 |
| **web UI**: `websocket` (view) + `web_ui` (control page, own node) | JPU (JPEG), CPU | `/image_jpeg`, detections, `/sorter/status` | live view with boxes (masks if `websocket` supports them), start/pause/stop, run log | 56 fps view (every frame, as in Stage 1) | browser disconnect has no effect on the robot; the hardware e-stop is always the final stop |
| **FR5 controller** (vendor) | arm controller | target poses, gripper commands | motion, gripper action, state | internal | collision → controller stops the arm; e-stop pressed → power to motors cut |

## 3. Compute allocation

*Stage 2 plan; measured figures are in section 1 and section 6.*

| Resource | Work assigned | Budget | Basis |
|----------|---------------|--------|-------|
| **BPU** (10 TOPS) | YOLOv8n-seg instance segmentation, 640x640 NV12 | ≤ 30 ms per frame, ≥ 30 fps, ≤ 60 % load | Stage 1 measured YOLOv8n detection at 7 ms, 56 fps, 21 % BPU load; segmentation adds the mask head, so the budget allows about 4x that |
| **ISP + VSE** (hardware) | demosaic, exposure, scaling 1920x1080 → 960x544 | 0 % CPU | Stage 1 |
| **JPU** (hardware) | JPEG for the web view | 0 % CPU | Stage 1: 56 fps |
| **CPU** (8x Cortex-A55) | camera node ~0.8 core; segmentation post-processing (mask decoding) ~0.5 core; tracker, localizer, sorter, supervisor, bridge, web together < 0.5 core | ≤ 2 of 8 cores | Stage 1 measured about 25 % of the CPU for camera + detection + JPEG + web |
| **FR5 controller** | inverse kinematics, motion planning, speed limits, collision detection, gripper Modbus | vendor | the RDK X5 never computes joint trajectories |
| **Off-board** | none | – | a laptop only opens the web page and is used for development; the robot works without it |

Why no off-board service: all models fit on the BPU with headroom; keeping
everything on the arm avoids network latency in the control loop and keeps
the system self-contained.

**Two concurrent workloads** (Stage 3 requirement): BPU segmentation of every
frame + CPU tracking and localisation of all objects, while the web UI streams
the annotated view.

## 4. ROS 2 node graph

As built: `ros/sorter.launch.py voice:=true speaker:=true` on the RDK X5,
`scripts/pick_run.py --voice` (the sorting loop, waiting for a voice
command), both started at power-on by `config/dreamkeeper.service`
(`scripts/dreamkeeper_boot.sh`), and the optional RViz view on the laptop
(`viz/view.launch.py`).

```mermaid
flowchart LR
  subgraph BOARD["RDK X5: ros/sorter.launch.py"]
    cam(["imx708_cam"])
    seg(["segmenter<br/>(BPU process)"])
    dec(["segmenter_decode<br/>(CPU process)"])
    st(["fr5_state<br/>(read only)"])
    sort(["sorter"])
    br(["fr5_bridge<br/>(plans, no motion)"])
    voice(["voice<br/>(Vosk, offline)"])
    spk(["speaker"])
  end
  run(["pick_run<br/>scripts/pick_run.py --voice,<br/>started at power-on"])
  viz(["RViz view, laptop (optional)<br/>viz_markers, robot_state_publisher, rviz2"])
  ctrl[["FR5 controller"]]
  web[["browser"]]
  mic[["USB microphone"]]
  bt[["Bluetooth speaker"]]

  cam -- "/image_yolo<br/>Image nv12 640x640 · 24-27 Hz" --> seg
  seg -. "shared memory" .-> dec
  dec -- "/perception/detections<br/>PerceptionTargets · 24-27 Hz" --> sort
  st -- "/fr5/state<br/>String (JSON) · 20 Hz" --> sort
  st -- "/fr5/state" --> br
  st -- "/fr5/state" --> run
  st -- "/fr5/state" --> spk
  sort -- "/sorter/status<br/>String (JSON) · 2 Hz" --> br
  sort -- "/sorter/status" --> run
  br -- "/fr5_bridge/plan<br/>String (JSON) · latched" --> run
  run -- "/fr5_bridge/lock<br/>String (JSON) · latched" --> br
  voice -- "/voice/command<br/>String (JSON)" --> run
  run -- "/pick_run/event<br/>String (JSON)" --> spk
  spk -- "/speaker/talking<br/>Bool · latched" --> voice
  mic == "ALSA (arecord), 16 kHz" ==> voice
  spk == "PulseAudio, Bluetooth A2DP" ==> bt
  ctrl == "state stream (SDK)" ==> st
  br == "IK, FK, joint limits<br/>(XML-RPC, read only)" ==> ctrl
  run == "MoveL, MoveGripper, StopMotion<br/>(XML-RPC)" ==> ctrl
  dec == "MJPEG over HTTP :8080" ==> web
  sort -- "/sorter/status" --> viz
  br -- "/fr5_bridge/plan" --> viz
  st -- "/fr5/state, /fr5/joint_states" --> viz
  dec -- "/sorter/view/compressed<br/>CompressedImage · 5 Hz" --> viz
```

Thin arrows are ROS 2 topics. Thick arrows are connections outside ROS
(SDK, XML-RPC, HTTP, audio). The dotted arrow is shared memory between the
segmenter's two processes: the BPU call holds Python's lock for its whole
run, so decoding runs in a process of its own. There are no ROS services or
actions. Only `pick_run.py` sends motion or gripper commands, and only after
a voice command (or, without `--voice`, after the operator types "go").
`/image_raw`, `/sorter/objects`, `/fr5/flange_pose`, `/voice/heard`,
`/speaker/say` and `/speaker/status` are published but nothing in the
pipeline reads them, so they are left out of the drawing (see the table).

### Topics

| Topic | Type | Publisher → subscribers | Rate |
|-------|------|-------------------------|------|
| `/image_yolo` | `sensor_msgs/Image` (nv12, 640x640, letterboxed) | imx708_cam → segmenter | 27 Hz (every camera frame at 1920x1080) |
| `/image_raw` | `sensor_msgs/Image` (nv12, 1920x1080) | imx708_cam → debugging tools | only when subscribed |
| `/perception/detections` | `ai_msgs/PerceptionTargets` (class, box, outline, grasp angle, timing per step) | segmenter_decode → sorter | 27 Hz |
| `/sorter/objects` | `ai_msgs/PerceptionTargets` (tracked objects: bin, stable, graspable, position and size in mm, grasp) | sorter → (none; for recording and checks) | 10 Hz |
| `/sorter/status` | `std_msgs/String`, JSON (objects with positions, grasps, next object, work cell) | sorter → fr5_bridge, pick_run, viz_markers | 2 Hz |
| `/fr5/state` | `std_msgs/String`, JSON (flange and TCP pose, joints, speed, at rest, errors, e-stop, mode, gripper position and fault, global speed) | fr5_state → sorter, fr5_bridge, pick_run, viz_markers | 20 Hz |
| `/fr5/flange_pose` | `geometry_msgs/PoseStamped` | fr5_state → (none; for tools) | 20 Hz |
| `/fr5/joint_states` | `sensor_msgs/JointState` | fr5_state → viz_markers | 20 Hz |
| `/fr5_bridge/plan` | `std_msgs/String`, JSON (steps, checks, IK), latched | fr5_bridge → pick_run, viz_markers | once per object and arm rest |
| `/fr5_bridge/lock` | `std_msgs/String`, JSON (`class`, optional `x`, `y`), latched | pick_run → fr5_bridge | during a pick: plan only this object |
| `/sorter/view/compressed` | `sensor_msgs/CompressedImage` (JPEG with outlines) | segmenter_decode → viz_markers | 5 Hz, only when subscribed |
| `/voice/command` | `std_msgs/String`, JSON (`cmd`: start, stop or sort; `classes`, `word`, `text`) | voice → pick_run | per recognised command |
| `/voice/heard` | `std_msgs/String` (every recognised phrase) | voice → (none; for the log) | per phrase |
| `/pick_run/event` | `std_msgs/String`, JSON (`event`: ready, command, starting, move, pick, holding, sorted, missed, failed, set_aside, paused, resumed, halted, done; with class, bin, reason) | pick_run → speaker | per event |
| `/speaker/talking` | `std_msgs/Bool`, latched | speaker → voice (then only "stop" counts) | on change |
| `/speaker/say` | `std_msgs/String` (clip names) | (operator, `ros2 topic pub`) → speaker | on demand |
| `/speaker/status` | `std_msgs/String`, JSON (connected, speaker address, talking, queue, last clip) | speaker → (none; for checks) | 1 Hz |

Inside the RViz view on the laptop, `viz_markers` publishes `/viz/markers`,
`/viz/joint_states` (for `robot_state_publisher`, which publishes `/tf`)
and `/viz/camera`. The board publishes no `/tf`.

### Connections outside ROS

| Connection | Between | What | Note |
|------------|---------|------|------|
| SDK state stream (Ethernet) | FR5 controller → fr5_state | poses, joints, speed, errors, e-stop, mode, gripper, every 40 ms | the controller serves it to one client at a time |
| XML-RPC (Ethernet) | fr5_bridge → FR5 controller | `GetInverseKin*`, `GetForwardKin`, `GetJointSoftLimitDeg`, `GetGripperConfig` | any other call is refused in the node before it is sent |
| XML-RPC (Ethernet) | pick_run.py → FR5 controller | `MoveL`, `MoveGripper`, `StopMotion` (on its own connection) | never changes the mode, enables the arm, resets errors or changes settings |
| shared memory | segmenter → segmenter_decode | model outputs and the frame | |
| HTTP, port 8080 | segmenter_decode → browser | MJPEG with outlines, 10 fps | |
| USB audio (ALSA, `arecord`) | USB microphone → voice | 16 kHz mono, 0.1 s chunks | speech recognition on the board's CPU, offline |
| PulseAudio → Bluetooth A2DP | speaker → JBL GO 2 | prepared speech clips (`sounds/*.wav`, made on the laptop with Piper) | the board has no internet; clips are not in the repo (voice licence) |
| systemd | `config/dreamkeeper.service` → `scripts/dreamkeeper_boot.sh` | at power-on: route to the controller, microphone level, the launch above, then `pick_run.py --voice` (restarted if it exits) | |

## 5. Calibration and timing

*Stage 2 plan; what was done is in [camera-calibration.md](../stage3/camera-calibration.md)
and section 6.*

| What | How | Result |
|------|-----|--------|
| Camera lens (intrinsics) | OpenCV calibration with a ChArUco board, ~20 views | focal length, centre, distortion (stored in `config/`) |
| Camera to flange (hand-eye) | arm moves to ~15 poses above a fixed ChArUco board; `cv2.calibrateHandEye` | camera pose relative to the wrist |
| Table height | touch the table with the closed gripper at 3 points | table plane in the robot base frame |
| Bins and workspace | teach with the arm at the bin centres and the table corners | `config/workspace.yaml` |

**Pixel → table position:** a pixel defines a ray from the camera; the
camera pose comes from the wrist pose and the hand-eye result; the ray is
intersected with the table plane. Objects lie on the table, so one camera
is enough.

**Timing between camera and arm:** positions are only computed from images
taken while the arm **stands still** (moving flag false for at least 100 ms
before and during the frame). This removes the need for exact time
synchronisation between camera frames and arm state; all messages still
carry time stamps from the RDK X5 clock for the logs and benchmarks.

## 6. Plan vs. as built

| Stage 2 plan | As built in Stage 3 | Details |
|--------------|---------------------|---------|
| YOLOv8n-seg with COCO classes | sorter_v3: YOLOv8n-seg trained on this project's own top-down photos, 5 classes (cup, banana, rpi_case, rdkx5_case, ruler); about 6 ms on the BPU. The COCO model missed most objects seen from above | [sorter-v1-model.md](../stage3/sorter-v1-model.md) |
| Camera at 960x544, 56 fps | 1920x1080, every frame processed (26.7 fps), 34 ms from camera to detections | [sorter-node.md](../stage3/sorter-node.md) |
| `segmenter` as one node | two processes (BPU, decode) joined by shared memory, because the BPU call holds Python's lock | [sorter-node.md](../stage3/sorter-node.md) |
| separate `tracker` and `localizer` nodes | both inside `sorter`, which also assigns bins, checks the grasp width and plans the grasp | [sorter-node.md](../stage3/sorter-node.md) |
| `fr5_bridge` reads the arm and executes moves | split: `fr5_state` reads the arm; `fr5_bridge` plans and checks but sends no motion; `pick_run.py` executes one pick, started by the operator | [arm-bridge.md](../stage3/arm-bridge.md) |
| `safety_supervisor` node, `/safety/stop` | checks in `fr5_bridge` (work cell, heights, speed, IK) and a watchdog in `pick_run.py` that calls `StopMotion`; the controller's collision detection and the e-stop stay the last line | [arm-bridge.md](../stage3/arm-bridge.md) |
| `sorter_msgs` messages, actions and services | `ai_msgs/PerceptionTargets` and JSON in `std_msgs/String`; no services or actions | section 4 |
| `/gripper/state` | gripper fields inside `/fr5/state` (the controller drives the gripper) | section 4 |
| web UI: `websocket` + `hobot_codec` + control page | the segmenter's own MJPEG browser view; no control page (picks are started from the command line); optional RViz view on the laptop | section 4 |
| `/tf` from the bridge | not published by the board; the RViz view builds it on the laptop from `/fr5/joint_states` | section 4 |
| the sorter runs the whole sorting loop | the loop is in `pick_run.py` (`--loop`, or `--voice`: started at power-on, moves on a spoken "start" or class word): look from home and a second view, pick, retry from home after a recoverable failure, set an object aside after 3 tries, stop when nothing pickable is left; objects already lying in a bin are left there | [arm-bridge.md](../stage3/arm-bridge.md) |
| (not in the plan) voice control | `voice` node: USB microphone, Vosk with a closed list of command words (start, stop, cup, banana, case, and "tool" for the ruler, also in the plural), offline on the CPU, next to the BPU model | [speaker.md](../stage3/speaker.md), `config/voice.json` |
| (not in the plan) speech output | `speaker` node: says what the robot does (object, bin, missed, dropped, emergency stop, arm error) through a Bluetooth speaker; while it talks, the voice node ignores everything but "stop" | [speaker.md](../stage3/speaker.md) |
| `config/workspace.yaml`, taught bins and table corners | `config/workcell.json` (home, bins, work-cell box), taught with `scripts/teach_pose.py` | [arm-bridge.md](../stage3/arm-bridge.md) |
| table height by touching it with the gripper | the calibration board's plane minus the board's thickness (-5.7 mm); checked on 2026-12-17 by touching the table with the fingertips at 3 points after the arm and table were moved: -5.9, -6.1 and -7.9 mm, so the value was kept | [camera-calibration.md](../stage3/camera-calibration.md) |
| objects as flat shapes on the table | per-class heights, or measured from two views (home and look pose) | [arm-bridge.md](../stage3/arm-bridge.md) |
