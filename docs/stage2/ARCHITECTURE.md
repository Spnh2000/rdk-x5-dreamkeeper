# Architecture: Vision-Guided Desk Sorter

**Stage 2 (Build), Challenge 2.** Companion documents: [PROPOSAL.md](PROPOSAL.md),
[ENGINEERING_PLAN.md](ENGINEERING_PLAN.md), [../../ROADMAP.md](../../ROADMAP.md).

The RDK X5 is the robot's **eyes and brain**: it runs the camera, the AI
models and all decisions. The Fairino FR5 controller is the **muscle**: it
plans and executes every motion and drives the gripper. The two talk over
Ethernet through Fairino's official SDK.

## 1. Data flow: sensors → AI → decision → actuators

```mermaid
flowchart LR
  subgraph SENS["Sensors"]
    CAM["IMX708 camera<br/>on the wrist"]
    ARMFB["FR5 joint encoders<br/>+ TCP pose"]
    GRIPFB["EPG40-050<br/>finger position"]
  end
  subgraph X5["RDK X5 (on the arm)"]
    ISP["ISP + VSE<br/>(hardware scaler)"]
    CAMN["imx708_cam<br/>NV12 960x544 → 640x640<br/>letterbox (CPU)"]
    SEG["segmenter<br/>YOLOv8n-seg on BPU"]
    TRK["tracker<br/>(CPU)"]
    LOC["localizer<br/>pixel → table (CPU)"]
    SORT["sorter<br/>state machine (CPU)"]
    SAFE["safety supervisor<br/>(CPU)"]
    BR["fr5_bridge<br/>Fairino SDK (CPU)"]
    WEB["web UI<br/>live view (JPU JPEG)<br/>+ control page"]
  end
  subgraph ARM["Fairino FR5"]
    CTRL["FR5 controller v3.9.8<br/>motion planning, collision detection"]
    ROBOT["6-axis arm"]
    GRIP["Jodell EPG40-050<br/>gripper (RS-485)"]
  end
  CAM -- "MIPI CSI-2" --> ISP --> CAMN
  CAMN -- "/image_yolo" --> SEG -- "masks, classes" --> TRK --> LOC
  ARMFB --> CTRL
  CTRL -- "state stream (SDK, 8 ms):<br/>TCP pose, gripper, errors" --> BR
  BR -- "/fr5/state" --> LOC
  LOC -- "objects in robot frame" --> SORT
  SORT -- "target poses, gripper commands" --> SAFE
  SAFE -- "checked commands" --> BR
  BR -- "Ethernet (SDK)" --> CTRL
  CTRL --> ROBOT
  CTRL -- "Modbus RTU" --> GRIP
  GRIPFB --> CTRL
  CAMN --> WEB
  SEG --> WEB
  SORT -- "status" --> WEB
  WEB -- "start / pause / stop" --> SORT
```

The RDK X5 never talks to the motors, encoders or gripper directly: every
command and every piece of arm and gripper state passes through the FR5
controller and the SDK. This path was tested in arm session A1
(2026-11-26): a 50 mm `MoveL` and a gripper close/open commanded from the
RDK X5 ([logs](../stage3/)).

**Still to verify:** the segmenter is planned, not built yet. Its speed on
the BPU (target ≤ 30 ms per frame), whether `ai_msgs/PerceptionTargets`
carries its masks, and whether the `websocket` view can draw masks (it
draws boxes, Stage 1) are measured and checked in Stage 3.

**One sorting cycle in this flow:**

1. The sorter sends the arm to the **survey pose**. Once the arm reports
   it has stopped, the segmenter's masks are tracked over a few frames for
   stable positions.
2. The localizer turns each object's mask centre into a position on the
   table, using the camera calibration, the wrist pose at the time the
   image was taken, and the table height. It also gives each object's angle
   and width from the mask.
3. The sorter picks the nearest graspable object and moves the camera
   **above it** for a close-up re-detection, which corrects the position.
4. The arm turns the gripper to the object's angle (last joint) and
   descends; the gripper closes; the sorter checks the finger position; the
   arm lifts and moves to the object's bin; the gripper opens; the arm
   returns.

## 2. Modules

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

```mermaid
flowchart LR
  cam(["imx708_cam"])
  seg(["segmenter"])
  trk(["tracker"])
  loc(["localizer"])
  sort(["sorter"])
  safe(["safety_supervisor"])
  br(["fr5_bridge"])
  codec(["hobot_codec"])
  web(["websocket<br/>(live view)"])
  ui(["web_ui<br/>(control page)"])

  cam -- "/image_yolo<br/>Image nv12 · 56 Hz" --> seg
  cam -- "/image_yolo" --> codec
  seg -- "/perception/detections<br/>PerceptionTargets · 30–56 Hz" --> trk
  seg -- "/perception/detections" --> web
  trk -- "/perception/tracks<br/>TrackArray · 30–56 Hz" --> loc
  br -- "/fr5/state<br/>ArmState · 20 Hz" --> loc
  br -- "/fr5/state" --> safe
  br -- "/fr5/state" --> sort
  loc -- "/sorter/objects<br/>ObjectArray · 10 Hz" --> sort
  br -- "/gripper/state<br/>GripperState · 10 Hz" --> sort
  sort == "/safety/move_to_pose (action)<br/>/safety/gripper (service)" ==> safe
  safe == "/fr5/move_to_pose (action)<br/>/fr5/gripper (service)" ==> br
  safe -- "/safety/stop<br/>Bool · event" --> br
  codec -- "/image_jpeg<br/>CompressedImage · 56 Hz" --> web
  sort -- "/sorter/status<br/>SorterStatus · 2 Hz" --> ui
  ui == "/sorter/command (service)" ==> sort
  ui == "/safety/reset (service)" ==> safe
```

Thin arrows are topics, thick arrows are services and actions. The sorter
never talks to the arm directly: every command passes the safety supervisor.
`websocket` is the TogetheROS package from Stage 1 and only displays; the
buttons need `web_ui`, a small node of this project that calls the
services. `/tf` is left out of the drawing (see the table).

### Topics

| Topic | Type | Publisher → subscribers | Rate |
|-------|------|-------------------------|------|
| `/image_yolo` | `sensor_msgs/Image` (nv12, 640x640) | imx708_cam → segmenter, hobot_codec | 56 Hz |
| `/image_raw` | `sensor_msgs/Image` (nv12, 960x544) | imx708_cam → debugging tools | 56 Hz, only when subscribed |
| `/perception/detections` | `ai_msgs/PerceptionTargets` (boxes, masks, classes) | segmenter → tracker, websocket | 30–56 Hz |
| `/perception/tracks` | `sorter_msgs/TrackArray` | tracker → localizer | 30–56 Hz |
| `/fr5/state` | `sorter_msgs/ArmState` (joints, TCP pose, moving flag, error code) | fr5_bridge → localizer, supervisor, sorter | 20 Hz |
| `/gripper/state` | `sorter_msgs/GripperState` (position, holding flag, fault) | fr5_bridge → sorter | 10 Hz |
| `/sorter/objects` | `sorter_msgs/ObjectArray` (class, x, y, angle, width, graspable) | localizer → sorter | 10 Hz |
| `/sorter/status` | `sorter_msgs/SorterStatus` (state, current object, counts, last error) | sorter → web_ui | 2 Hz |
| `/safety/stop` | `std_msgs/Bool` | supervisor → fr5_bridge | on event |
| `/image_jpeg` | `sensor_msgs/CompressedImage` | hobot_codec → websocket | 56 Hz |
| `/tf` | `tf2_msgs/TFMessage` (base → flange → camera) | fr5_bridge, static calibration | 20 Hz |

### Services and actions

| Name | Kind | Type | Server ← client | Purpose |
|------|------|------|-----------------|---------|
| `/safety/move_to_pose`, `/fr5/move_to_pose` | action | `sorter_msgs/action/MoveToPose` (goal: pose, linear/joint, speed; feedback: distance left; result: success, error code) | supervisor ← sorter; bridge ← supervisor | every arm motion |
| `/safety/gripper`, `/fr5/gripper` | service | `sorter_msgs/srv/Gripper` (position, speed, force → final position, holding) | supervisor ← sorter; bridge ← supervisor | open, close, grasp |
| `/sorter/command` | service | `sorter_msgs/srv/Command` (start, pause, resume, stop, classes to sort) | sorter ← web_ui | user control |
| `/safety/reset` | service | `std_srvs/srv/Trigger` | supervisor ← web_ui | clear a stop after the cause is fixed |

## 5. Calibration and timing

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
