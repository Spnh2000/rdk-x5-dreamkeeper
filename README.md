# Vision-Guided Desk Sorter on the RDK X5

D-Robotics **Robotics Dream Keeper Challenge 2026 Winter**, Stage 3.

A Fairino FR5 arm with an RDK X5 and an IMX708 camera on its wrist tidies a
desk:

- A YOLOv8n-seg model trained for this project finds the objects on the
  board's BPU.
- The arm picks each object with a Jodell gripper and puts it into its bin.
- It is controlled by voice ("start", "stop", "cup", ...) and talks back
  through a Bluetooth speaker.

Everything runs on the board, offline. At run time the laptop is only
needed for the RViz view.

| Object | Bin |
|--------|-----|
| cup | A |
| banana | B |
| Raspberry Pi case, RDK X5 case | C |
| ruler | D |

**Demo video:** https://youtu.be/NpMjv79d2dc

![The arm sorting the desk (left), the camera view with the detected objects and RViz with the robot and the planned grasp (right)](docs/stage3/demo.gif)

*Left: the FR5 sorting the desk. Middle: the wrist camera with the objects
the BPU model found. Right: RViz with the arm, the objects and the planned
pick.*

## Measured

| What | Result |
|------|--------|
| Segmentation on the BPU | `sorter_v3` (YOLOv8n-seg, 5 classes, INT8, 640x640): **6.0 ms, 165 fps**; BPU **20 %** busy in the live pipeline |
| Live pipeline | 1920x1080 camera at **24 fps**, every frame segmented; **33 ms** from camera frame to detections |
| Grasp position | the grasp seen from home and again from straight above agree within **3.4 mm** (median) |
| Sorting (preliminary) | 27 objects sorted in 45 logged attempts, **none into a wrong bin**; 58 s per object at safe speeds. A planned 20-object run follows |
| Speech | command words recognised offline on the CPU (Vosk); spoken replies from prepared clips |

Full table, the BPU proof and how to reproduce:
[docs/stage3/benchmarks.md](docs/stage3/benchmarks.md).

## How it works

```mermaid
flowchart LR
  CAM["IMX708 on the wrist"] --> CN["imx708_cam"]
  CN -- "1920x1080 NV12" --> SEG["segmenter<br/>YOLOv8n-seg on the BPU"]
  SEG -- "/perception/detections" --> SOR["sorter<br/>table positions, grasps"]
  ST["fr5_state<br/>arm state"] --> SOR
  SOR --> BR["fr5_bridge<br/>pick plan, checks, IK"]
  BR --> RUN["pick_run<br/>moves, watchdog"]
  MIC["USB microphone"] --> VO["voice<br/>Vosk"]
  VO -- "/voice/command" --> RUN
  RUN -- "/pick_run/event" --> SPK["speaker<br/>JBL GO 2, Bluetooth"]
  RUN -- "MoveL, gripper" --> FR5["FR5 controller<br/>+ Jodell gripper"]
  FR5 -- "state stream" --> ST
```

1. **"Start"** (or a class word): the runner checks that the arm is ready
   and the speaker says "Starting. Please stand clear of the arm."
2. From the home pose the segmenter finds the objects. The sorter turns
   each mask into a footprint on the table. The camera calibration and the
   arm pose turn pixels into rays; these are projected onto the table and
   onto the plane of the object's top, at its known height. It also plans a
   grasp that fits the gripper.
3. The bridge turns the grasp into a pick plan: look, open, above, down,
   close, lift, to the bin, release, home. Every step is checked against the
   work cell, the heights and the controller's inverse kinematics.
4. The runner moves above the object, looks again from closer and plans
   again, then picks and places. A watchdog checks every move.
5. It goes on until the table is tidy. A failed try is repeated from home,
   up to 3 times per object.

Modules, topics, interfaces and failure handling:
[docs/stage2/ARCHITECTURE.md](docs/stage2/ARCHITECTURE.md).

## Hardware

| Part | Model | Connection |
|------|-------|------------|
| Board | RDK X5 (8x Cortex-A55, 10 TOPS BPU), on the arm's wrist | |
| Camera | Arducam IMX708 wide (Raspberry Pi Camera Module 3 sensor) | MIPI CSI-2 + I2C, own driver (Stage 1, below) |
| Arm | Fairino FR5, controller software 3.9.8 | Ethernet: XML-RPC commands, state stream |
| Gripper | Jodell EPG40-050 | through the arm controller |
| Microphone | USB microphone | USB audio |
| Speaker | JBL GO 2 | Bluetooth (A2DP) |
| Laptop (optional) | Ubuntu 22.04, ROS 2 Humble | RViz view, model training, speech clips |

## Quick Start

### 1. Board and camera

Flash RDK OS 3.5.0, connect the IMX708 to CAM0 and install its driver as
in [Stage 1: Setup](#setup) below, using the clone of step 2
(`sudo ~/dreamkeeper/scripts/install_driver.sh`, then a power cycle).

### 2. Code and dependencies (board)

```bash
git clone https://github.com/Spnh2000/rdk-x5-dreamkeeper.git ~/dreamkeeper
pip3 install --user vosk==0.3.45
mkdir -p ~/models && cd ~/models
wget https://alphacephei.com/vosk/models/vosk-model-small-en-us-0.15.zip
unzip vosk-model-small-en-us-0.15.zip
```

Without internet on the board, download on the laptop and copy the files
with `scp`. Also needed:

- **Fairino Python SDK** v2.2.8 (matching controller software 3.9.8). Its
  `fairino/` package goes into `~/fairino_sdk/`. It is pure Python with the
  standard library only.
- **The model** `~/models/sorter_v3.bin`. Dataset, training
  (`scripts/train_seg.py`) and conversion for the BPU
  (`scripts/convert_sorter.sh`, OpenExplorer 1.2.8) are described in
  [docs/stage3/sorter-v1-model.md](docs/stage3/sorter-v1-model.md).
- **Speech clips**: made on the laptop with Piper by
  `scripts/make_speech.py` (the steps are in its header) and copied to
  `~/dreamkeeper/sounds/` on the board (create the folder first). The speaker is paired once:
  [docs/stage3/speaker.md](docs/stage3/speaker.md).
- TogetheROS Humble, `hobot_dnn`, OpenCV and numpy come with the RDK OS
  image.

### 3. Private settings (board)

The controller's address is never stored in the repository:

```bash
mkdir -p ~/.config/dreamkeeper
cat > ~/.config/dreamkeeper/fr5.env <<'EOF'
FR5_IP=<arm controller address>
FR5_LOCAL_IP=<a free address for the board in the controller's network>
GLOBAL_PCT=25
EOF
chmod 600 ~/.config/dreamkeeper/fr5.env
```

### 4. Calibration and work cell

- **Camera** (lens and hand-eye): `config/camera_imx708_1920x1080.json`,
  `config/hand_eye_fr5.json`. Only redo them if the camera mount changes:
  [docs/stage3/camera-calibration.md](docs/stage3/camera-calibration.md).
- **Bins, home and views** (`config/workcell.json`): jog the arm on the
  pendant over each one, with tool 1 and work object 1 active, and store the
  pose while the pipeline runs:

  ```bash
  python3 ~/dreamkeeper/scripts/teach_pose.py bin_A --date 2026-12-17   # bin_B .. bin_D, home, view_2
  ```

- The table height, object heights and gripper forces are in the same file:
  [docs/stage3/arm-bridge.md](docs/stage3/arm-bridge.md#the-work-cell).

### 5. Launch

First go through the checklist in
[docs/stage3/safety-and-recovery.md](docs/stage3/safety-and-recovery.md#before-the-arm-moves):

- someone at the emergency stop;
- on the pendant: automatic mode, the arm enabled, global speed 25 %, tool 1
  and work object 1.

**At power-on, with voice control** (how the demo runs):

```bash
sudo cp ~/dreamkeeper/config/dreamkeeper.service /etc/systemd/system/
sudo systemctl daemon-reload && sudo systemctl enable --now dreamkeeper
```

When the speaker says **"Sorter ready."**, say one of these:

| Say | Effect |
|-----|--------|
| "start" | sorts everything |
| "cup", "banana" | sorts only that class |
| "case" | sorts both cases |
| "tool" | sorts only the ruler |
| "stop" | the arm stops at once and waits; "start" carries on |

**From the laptop, with RViz** (typed "go" instead of voice). First stop
the service, so that only one runner drives the arm:

```bash
ssh -t sunrise@<board-ip> 'sudo systemctl disable --now dreamkeeper; ~/dreamkeeper/scripts/stop_sorter.sh'
GLOBAL_PCT=25 scripts/sort_demo.sh   # on the laptop; also needs ~/.config/dreamkeeper/fr5.env there
```

**Views:** the camera picture with outlines and grasps is at
`http://<board-ip>:8080/`. RViz on the laptop shows the arm, the scene and the
camera picture (`viz/run_viz.sh`, see
[docs/stage3/rviz-view.md](docs/stage3/rviz-view.md)).

### 6. Stop

```bash
# say "stop", or press the emergency stop on the pendant
sudo systemctl stop dreamkeeper; ~/dreamkeeper/scripts/stop_sorter.sh   # everything off
sudo systemctl disable dreamkeeper                                      # no start at power-on
```

### 7. Restart and recovery

```bash
sudo systemctl stop dreamkeeper; ~/dreamkeeper/scripts/stop_sorter.sh; sudo systemctl start dreamkeeper
tail -30 ~/voice_run.log          # what the runner did, and why it stopped
```

[docs/stage3/safety-and-recovery.md](docs/stage3/safety-and-recovery.md)
covers:

- an arm error;
- the arm stopped while holding an object;
- a camera, speaker or network problem;
- the known issues.

## Safety

- **Emergency stop** on the pendant, with someone at it whenever the arm is
  enabled. The voice command **"stop"** also stops the arm within the
  current move.
- **Speeds:** global speed 25 % at most (the runner refuses more); each move
  at most 30 % of that, tool speed at most 350 mm/s.
- **Checks before every move:** the work-cell box, the fingertips above the
  table, travel heights above the bins and objects, and the controller's
  inverse kinematics (no wrist flips, no singularity).
- **Watchdog during every move:** it stops the arm on any of these:
  - a controller error, an e-stop or a safety stop;
  - an arm state older than 0.5 s;
  - a speed above the plan;
  - leaving the straight path by 15 mm;
  - the fingertips within 3 mm of the table;
  - an object dropping out of the gripper.
- **A beep before every arm move.** Any stop leaves the arm standing and the
  gripper as it is.
- **The software never touches the controller's settings.** It does not
  change the mode, enable the arm or clear errors; only the operator does.

Details: [docs/stage3/safety-and-recovery.md](docs/stage3/safety-and-recovery.md).

## Documentation

| Document | Content |
|----------|---------|
| [docs/stage2/ARCHITECTURE.md](docs/stage2/ARCHITECTURE.md) | data flow, modules, ROS 2 graph, topics and interfaces, failure modes |
| [docs/stage3/sorter-node.md](docs/stage3/sorter-node.md) | vision pipeline: segmenter, positions on the table, grasp plans, timing |
| [docs/stage3/arm-bridge.md](docs/stage3/arm-bridge.md) | pick plans, checks, work cell, gripper, sorting loop, test log |
| [docs/stage3/camera-calibration.md](docs/stage3/camera-calibration.md) | lens and hand-eye calibration, accuracy |
| [docs/stage3/sorter-v1-model.md](docs/stage3/sorter-v1-model.md) | dataset, training and BPU conversion of the model (v1 to v3) |
| [docs/stage3/benchmarks.md](docs/stage3/benchmarks.md) | benchmark table, BPU proof, sorting results |
| [docs/stage3/safety-and-recovery.md](docs/stage3/safety-and-recovery.md) | safety, safe shutdown, recovery, known issues |
| [docs/stage3/speaker.md](docs/stage3/speaker.md) | speech output, Bluetooth pairing, voice commands |
| [docs/stage3/rviz-view.md](docs/stage3/rviz-view.md) | RViz view on the laptop |
| [docs/stage2/PROPOSAL.md](docs/stage2/PROPOSAL.md), [ROADMAP.md](ROADMAP.md) | concept, targets, milestones |

## Software versions

Tested with:

| Where | Component | Version |
|-------|-----------|---------|
| board | RDK OS / kernel | 3.5.0 / 6.1.83 |
| board | Python | 3.10.12 |
| board | TogetheROS Humble | 2.5.2 |
| board | `hobot-dnn` | 3.0.4 |
| board | `dnn-node` | 2.6.1 |
| board | `ai-msgs` | 2.0.1 |
| board | BPU runtime | 1.24.5 |
| board | numpy / OpenCV | 1.26.4 / 4.11.0 |
| board | Vosk / model | 0.3.45 / `vosk-model-small-en-us-0.15` |
| board | BlueZ / PulseAudio | 5.64 / 15.99.1 |
| board | Fairino Python SDK | 2.2.8 (controller software 3.9.8) |
| laptop | Ultralytics / PyTorch / ONNX (training) | 8.4.226 / 2.14.1+cpu / 1.23.2 |
| laptop | OpenExplorer (BPU conversion) | `ai_toolchain_ubuntu_20_x5_cpu:v1.2.8` (hb_mapper 1.24.3) |
| laptop | piper-tts / voice (speech clips) | 1.9.1 / `en_US-lessac-medium` |

## Repository

| Folder | Content |
|--------|---------|
| [ros/](ros/) | ROS 2 nodes and `sorter.launch.py` (camera, segmenter, sorter, arm state, bridge, voice, speaker) |
| [scripts/](scripts/) | the runner `pick_run.py`, planning, calibration, teaching, training, conversion, start and stop scripts |
| [config/](config/) | camera calibration, work cell, voice words, speech clips, systemd service |
| [viz/](viz/) | RViz view for the laptop |
| [driver/](driver/) | IMX708 kernel driver for the RDK X5 (Stage 1) |
| [docs/](docs/) | documentation and evidence of each stage |

## Stage 2: robot design

The design that turned the Stage 1 camera + AI pipeline into this robot: a
**Fairino FR5** arm with a **Jodell EPG40-050** gripper and the RDK X5 +
IMX708 camera on its wrist, sorting desk objects into bins.

| Document | Content |
|----------|---------|
| [ROADMAP.md](ROADMAP.md) | milestones through the final demo |
| [docs/stage2/PROPOSAL.md](docs/stage2/PROPOSAL.md) | concept, user, capabilities, innovation, measurable targets |
| [docs/stage2/ARCHITECTURE.md](docs/stage2/ARCHITECTURE.md) | data flow, modules and failure modes, compute allocation, ROS 2 graph |
| [docs/stage2/ENGINEERING_PLAN.md](docs/stage2/ENGINEERING_PLAN.md) | parts list, schedule, top five risks, repository structure |

## Stage 1: IMX708 camera + YOLO on the BPU

Board bring-up, a camera sensor the RDK X5 does not support out of the box,
and real-time YOLO object detection on the board's BPU.

- **Board:** RDK X5 (8x Cortex-A55, 10 TOPS BPU), RDK OS 3.5.0
  (Ubuntu 22.04.5, kernel 6.1.83, TogetheROS Humble)
- **Sensor:** Arducam IMX708 12 MP camera (Raspberry Pi Camera Module 3 sensor,
  wide-angle lens) on the CAM0 port
- **Interfaces:** video over **MIPI CSI-2** (2 lanes), sensor control over
  **I2C** (bus 6, controller `341d0000.i2c`, address `0x1a`); to Linux it is a
  **V4L2** device (`/dev/video8`), to ROS 2 a topic (`/image_raw`)

| What | Result (measured on the board) |
|------|--------------------------------|
| Camera | 1920x1080 sensor mode, scaled in hardware, **56 fps** NV12 into ROS 2 |
| YOLO | YOLOv8n 640x640 on the BPU: **6-7 ms** inference, **56 detections/s** (every frame), 18 ms from frame to result, BPU load 21 % |
| View | JPEG (hardware encoder) + boxes in the browser at `http://<board-ip>:8000` |
| Load | ~25 % of the 8 CPU cores for the whole pipeline |

### How it works

```mermaid
flowchart LR
  S["IMX708"] -- "MIPI CSI-2" --> P["CSI → SIF → ISP → VSE<br/>/dev/video8 (V4L2, NV12)"]
  S -. "I2C bus 6, 0x1a" .- D["imx708.ko<br/>(this repo)"]
  P --> C["imx708_cam<br/>ROS 2 node"]
  C -- "/image_raw 960x544" --> X["any subscriber"]
  C -- "/image_yolo 640x640" --> Y["dnn_node_example<br/>YOLOv8n on the BPU"]
  C -- "/image_yolo" --> J["hobot_codec<br/>JPEG encoder"]
  Y -- "/hobot_dnn_detection" --> W["websocket :8000"]
  J -- "/image_jpeg" --> W
```

1. **Driver** ([driver/](driver/)): the Raspberry Pi kernel driver `imx708.c`
   ported to the X5 camera pipeline (one 1920x1080 mode, 56 fps), a device
   tree overlay for CAM0, and the X5 ISP files (borrowed from the IMX477).
   The board runs its camera pipeline in V4L2 mode
   (sensor → CSI → SIF → ISP → VSE); the vendor daemon `cam-service` drives the ISP.
2. **Camera node** ([ros/imx708_cam_node.py](ros/imx708_cam_node.py)): reads
   NV12 frames from `/dev/video8` with plain V4L2 memory-mapped streaming and
   publishes `sensor_msgs/Image` (`nv12`). It can also publish a letterboxed
   640x640 copy (`/image_yolo`, aspect ratio kept, black bars) for the detector.
3. **YOLO launch** ([ros/imx708_yolo.launch.py](ros/imx708_yolo.launch.py)):
   the camera node + the TogetheROS `dnn_node_example` (YOLOv8n, BPU) +
   `hobot_codec` (hardware JPEG) + `websocket` (web view).

Why the 640x640 topic: `dnn_node_example` resizes NV12 input that is not
already the model size with the VSE through the HBN camera stack, which is not
loaded in V4L2 mode (`Resize nv12 img fail!`). With a 640x640 input it skips
that resize, and the boxes (in 640x640 pixels) line up with the image shown
in the browser.

### Stage 1 evidence

| # | Deliverable | Evidence |
|---|-------------|----------|
| 1 | Flash + SSH | [flash with `dd`](docs/stage1/01-flash.png), [boot, Wi-Fi, internet, SSH session](docs/stage1/02-ssh.png) |
| 2 | Sensor: IMX708 camera over **MIPI CSI-2** (video) + **I2C** (control), as **V4L2** `/dev/video8` and **ROS 2** node `/imx708_cam` | [sensor on I2C bus 6](docs/stage1/03-camera-i2c.png), [driver + V4L2 + ROS 2 log, 56 fps](docs/stage1/04-sensor.log), [camera frame from `/image_raw`](docs/stage1/04-camera-frame.jpg) |
| 3 | AI task: YOLOv8n object detection on the **BPU** | [browser view with boxes](docs/stage1/05-yolo-browser.png), [annotated frame](docs/stage1/05-yolo-detections.jpg), [animation](docs/stage1/05-yolo-demo.gif), [log: 56 detections/s, BPU timing](docs/stage1/05-yolo.log) |
| 4 | GitHub repository | this README (setup, commands, dependencies, troubleshooting) |

![YOLOv8n on the RDK X5 BPU with the IMX708 camera](docs/stage1/05-yolo-demo.gif)

The I2C scan (`0x1a` IMX708, `0x0c` focus motor, `0x50`/`0x58` EEPROM) was
taken before the driver was set up. Do not repeat it on a running system: see
[Troubleshooting](#the-camera-delivers-no-frames-stuck-i2c-bus). Serial-like
strings (a disk volume serial, a network profile UUID) are greyed out in the
screenshots.

### Setup

Everything below runs **on the board** unless noted. The commands use a
clone in `~/rdk-x5-dreamkeeper`; with the Stage 3 clone in `~/dreamkeeper`,
use that path instead.

#### 1. Flash, boot, network

```bash
# on a Linux PC; check the device name with lsblk first, dd overwrites it
sudo dd if=rdk-x5-ubuntu22-preinstalled-desktop-3.5.0-arm64.img of=/dev/mmcblk0 \
        bs=4M status=progress conv=fsync
```

Boot the board (user `sunrise`, password `sunrise`), join Wi-Fi with
`sudo nmcli device wifi connect "<ssid>" password "<password>"`,
then work over SSH: `ssh sunrise@<board-ip>`.

#### 2. Connect the camera

With the board powered off, plug the camera ribbon into **CAM0**.

#### 3. Install the driver

```bash
git clone https://github.com/Spnh2000/rdk-x5-dreamkeeper.git ~/rdk-x5-dreamkeeper
cd ~/rdk-x5-dreamkeeper
sudo scripts/install_driver.sh
```

The script builds and installs the kernel module, the device tree overlay,
the ISP helper library and tuning, and writes `/boot/config.txt` (V4L2 camera
mode + overlay, old file backed up). The first run also prepares the kernel
header tree (about 2 minutes). Details: [driver/README.md](driver/README.md).

Then **power-cycle** the board (a soft reboot does not reset the sensor):

```bash
sudo systemctl stop cam-service; sync; sudo poweroff
# wait ~15 s, unplug the power for ~10 s, plug it back in
```

#### 4. Check the sensor

```bash
lsmod | grep imx708
sudo dmesg | grep -E "imx708 6-001a: (chip|camera)"
#   imx708 6-001a: chip id try 0: ret 0 val 0x708
#   imx708 6-001a: camera module ID 0x0301
v4l2-ctl -d /dev/video8 --list-formats-ext     # NV12, 64x64 .. 1920x1080 (only while the camera is idle)
systemctl is-active cam-service                # must be active
```

#### 5. Run

```bash
source /opt/tros/humble/setup.bash

# camera + YOLO + web view, then open http://<board-ip>:8000
ros2 launch ~/rdk-x5-dreamkeeper/ros/imx708_yolo.launch.py

# camera only (web view without detection)
ros2 launch ~/rdk-x5-dreamkeeper/ros/imx708_yolo.launch.py yolo:=false

# another detector from dnn_node_example's config/ folder
ros2 launch ~/rdk-x5-dreamkeeper/ros/imx708_yolo.launch.py config:=yolov11workconfig.json

# just the camera node
python3 ~/rdk-x5-dreamkeeper/ros/imx708_cam_node.py
```

Stop with Ctrl-C. For a launch running in the background or in another
session: `~/rdk-x5-dreamkeeper/scripts/stop_yolo.sh` (add `--nginx` to also
stop the web server).

#### 6. Look at the results

```bash
source /opt/tros/humble/setup.bash
ros2 node list                                   # /imx708_cam /dnn_example /websocket /hobot_codec_...
ros2 topic hz /image_yolo                        # ~56
ros2 topic hz /hobot_dnn_detection               # ~56
ros2 topic echo /hobot_dnn_detection --once      # targets: type, rect, confidence + timing (perfs)
sudo hrut_somstatus                              # temperatures, clocks, BPU load ("ratio" column)
```

### Reference

#### Launch arguments (`imx708_yolo.launch.py`)

| Argument | Default | Meaning |
|----------|---------|---------|
| `yolo` | `true` | run YOLO; `false` = camera + web view only |
| `config` | `yolov8workconfig.json` | file in `/opt/tros/humble/lib/dnn_node_example/config/` (also `yolov11workconfig.json`, `yolov5workconfig.json`, ...) |
| `width`, `height` | `960`, `544` | size of `/image_raw` |

#### Camera node parameters (`imx708_cam_node.py`)

| Parameter | Default | Meaning |
|-----------|---------|---------|
| `device` | `/dev/video8` | V4L2 capture device (the VSE output) |
| `width`, `height` | `960`, `544` | any even size from 64x64 to 1920x1080; the VSE scales in hardware |
| `topic` | `/image_raw` | full image |
| `yolo_topic` | `""` (off) | letterboxed square copy; the launch file sets `/image_yolo` |
| `yolo_size` | `640` | side of the square, = the model input size |
| `frame_id` | `camera` | header frame id |
| `log_fps` | `true` | log the camera frame rate every 5 s |

A topic is only filled while something subscribes to it; both carry the
same time stamp for a given frame.

#### Topics

| Topic | Type | Content |
|-------|------|---------|
| `/image_raw` | `sensor_msgs/Image` | `nv12`, 960x544 |
| `/image_yolo` | `sensor_msgs/Image` | `nv12`, 640x640, picture 640x362 at y=138 |
| `/image_jpeg` | `sensor_msgs/CompressedImage` | JPEG of `/image_yolo` (of `/image_raw` with `yolo:=false`) |
| `/hobot_dnn_detection` | `ai_msgs/PerceptionTargets` | boxes in `/image_yolo` pixels, class, confidence, timing |

### Dependencies

All are part of the RDK OS 3.5.0 desktop image:

- TogetheROS Humble (`/opt/tros/humble`): `dnn_node_example` 2.6.1,
  `hobot_codec` 2.3.5, `websocket` 2.3.2 (tested versions)
- YOLO models in `/opt/hobot/model/x5/basic/` (`yolov8_640x640_nv12.bin`)
- Python 3.10 with `rclpy`, `numpy`, `cv2` (OpenCV)
- `cam-service` (vendor camera daemon, enabled by default)
- For the driver build: `hobot-kernel-headers`, `gcc`/`make`, `dtc`
  (`sudo apt install hobot-kernel-headers build-essential device-tree-compiler` if missing)
- `v4l-utils` for `v4l2-ctl` (checks only)

### Troubleshooting

#### The camera delivers no frames (stuck I2C bus)

Symptoms: the camera node logs `no frame from camera within 10.0 s`, and
`sudo dmesg | grep -E "imx708|341d0000"` shows
`i2c_designware 341d0000.i2c: controller timed out`, `chip id ... ret -5` or
`imx708 6-001a: Failed to write reg 0x0100`.

The sensor holds its I2C bus. **Only a power cut clears it**, a `reboot` does
not, re-binding the driver does not:

```bash
sudo systemctl stop cam-service; sync; sudo poweroff
# wait ~15 s, unplug the power for ~10 s, plug it back in
```

What triggers it, so avoid:

- user-space access to bus 6 while the driver owns the sensor
  (`i2cdetect` on bus 6, `i2cget`, ...)
- the TogetheROS `mipi_cam` node (below)
- soft reboots with the camera in use: restart with the power cycle above

Never unbind the I2C controller `341d0000.i2c`: that hung the kernel.

If the kernel log shows **no** I2C errors, another program probably opened
`/dev/video8` while the node was streaming. Even `v4l2-ctl -d /dev/video8 --info`
does it: when it closes the device the pipeline resets (`vs-sif ... sif0 reset
done`) and the stream stops. Run `v4l2-ctl` only while the camera is idle, then
restart the node.

#### `mipi_cam` / `hobot_usb_cam` do not work

`mipi_cam` uses the HBN camera stack, which is not loaded in V4L2 mode, and
only knows the vendor's sensors (`There are no available host`); it can also
leave the I2C bus stuck. `hobot_usb_cam` only takes MJPEG/YUYV/UYVY, while
`/dev/video8` delivers NV12. Use `imx708_cam_node.py` instead.

#### `Resize nv12 img fail!` / `Can't open vse src fd /dev/vs-vse0_src`

`dnn_node_example` got an image that is not the model input size and tried to
resize it with the VSE through HBN. Feed it `/image_yolo` (640x640), as
`imx708_yolo.launch.py` does.

#### Boxes do not match the picture in the browser

The detections are in pixels of the image YOLO saw. The launch file encodes
`/image_yolo` for the browser for that reason; if you change topics, keep the
web view on the same image as the detector.

#### Nodes keep running after stopping the launch

Run `scripts/stop_yolo.sh`. Do not stop `ros2 launch` with SIGTERM
(`kill <pid>`): it then exits at once and leaves its nodes running. The
`nginx` web server on port 8000 stays up on purpose; the next launch reuses
it (`stop_yolo.sh --nginx` stops it).

#### Other notes

- `sif frame size incorrect` kernel lines at stream start/stop are harmless.
- `cam-service` must be running for `/dev/video8` to deliver frames.
- OpenCV's `cv2.VideoCapture(8, cv2.CAP_V4L2)` gives BGR frames but cannot
  deliver raw NV12 (with `CAP_PROP_CONVERT_RGB=0` the read fails), hence the
  plain V4L2 code in the node.
- In rclpy, assign image data as `array.array('B', ...)`: plain `bytes` are
  checked element by element (1.5 fps instead of 56).
- A rebuilt driver only loads after a restart (the pipeline holds the module).
- Colours are plausible but not calibrated (the ISP tuning is the IMX477's).
  Autofocus is not driven; the lens stays at its rest focus.

## License and credits

GPL-2.0 (see [LICENSE](LICENSE)).

- **Camera driver:** derived from the Raspberry Pi Linux `imx708.c`
  (Copyright (C) 2022 Raspberry Pi Ltd, GPL-2.0). The overlay is modelled on
  D-Robotics' IMX477 overlay.
- **D-Robotics:** TogetheROS, `hobot_dnn` and the OpenExplorer toolchain run
  and convert the model. The Stage 1 YOLO, JPEG and web view are their
  packages.
- **Used, not included in this repository:**
  - Ultralytics YOLOv8 (training);
  - Vosk and its English model (speech recognition);
  - Piper and the `en_US-lessac-medium` voice (speech clips; the voice has
    its own licence, see its model card);
  - the Fairino Python SDK and Fairino's FR5 robot description (RViz,
    fetched by `scripts/fetch_fr5_model.sh`).
