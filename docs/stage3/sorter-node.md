# ROS 2 sorter pipeline (dry run)

Date: 2026-12-11. Board: RDK X5 (8x Cortex-A55, 4 GB), RDK OS 3.5.0, ROS 2
Humble with TogetheROS. Model: sorter_v3 (see [sorter-v1-model.md](sorter-v1-model.md)).

The pipeline finds the sorting objects, tracks them, and decides which one to
pick next and where to grasp it. **It does not move the arm**: the sorter node
has no arm connection, and only logs and publishes what it would do.

## Nodes and topics

```
imx708_cam ──/image_raw (1920x1080 NV12)
           └─/image_yolo (640x640 NV12, letterboxed)──> segmenter ──┐
                                                    (BPU process)   │ shared memory
                                                                    v
                                     /perception/detections <── segmenter_decode
                                                │               (CPU process, browser view :8080)
                                                v
                                             sorter ──> /sorter/objects (10 Hz)
                                                    └─> /sorter/status  (2 Hz, JSON)
```

| node | file | does |
|------|------|------|
| `imx708_cam` | `ros/imx708_cam_node.py` | V4L2 capture, stamps each frame when it is dequeued, letterboxes a 640x640 copy for the model |
| `segmenter` | `ros/segmenter_node.py` | newest frame -> `forward()` on the BPU -> copies the outputs and the frame into a shared-memory slot |
| `segmenter_decode` | same file, worker process | decodes boxes and masks, outlines, grasp rectangles; publishes; serves the browser view; logs timing |
| `sorter` | `ros/sorter_node.py` | tracks objects over frames, assigns bins, picks the next object and its grasp point |

`/perception/detections` (`ai_msgs/PerceptionTargets`), one target per object,
in camera pixels:

- `type` = class, `rois[0]` = box, `points[0]` = outline (type `contour`,
  simplified to 1% of its perimeter);
- attributes `conf`, `centre_x`, `centre_y`, `length_px`, `width_px`,
  `angle_deg` (grasp across the short side), `area_px`;
- cups also `body_x`, `body_y`, `body_r`: the largest circle inside the mask,
  which is the mug body without its handle;
- `perfs[]`: one entry per step (receive, wait, bpu, copy, handover, decode,
  total), each with its start and end time.

`/sorter/objects` (`PerceptionTargets`): one target per tracked object with
`track_id` and the attributes `bin`, `stable`, `graspable`, `seen`, `next`,
`grasp_x`, `grasp_y`, `grasp_angle_deg`.

`/sorter/status` (`std_msgs/String`, JSON): `state` (`dry run` or
`waiting for detections`), `detections_hz`, the object list, `next` and the
number of objects per bin.

## Sorter logic

| step | rule | parameter (default) |
|------|------|---------------------|
| match | each detection to the track with the highest box IoU | `match_iou` (0.3) |
| class | confidence-weighted vote over the track's detections | - |
| stable | seen in at least 8 of the last 10 frames, centre moved less than 15 px | `stable_frames` (8), `window` (10), `max_move_px` (15) |
| drop | track not seen for 0.5 s | `lost_s` (0.5) |
| not graspable | not stable, or within 10 px of the image border, or too wide for the gripper | `border_px` (10), `gripper_max_mm` (28) |
| grasp point | cup: centre of the body circle; other objects: centre of the rotated rectangle, across its short side | - |
| next object | graspable object with the most free space around its box; ties go to the higher confidence | - |

Bins: cup -> A, banana -> B, rpi_case and rdkx5_case -> C, ruler -> D.

The width check needs millimetres per pixel, which comes from the camera
calibration. That is not done yet (`mm_per_px` = 0), so the check is off and
the node says so at start-up.

## Why two processes

The first version ran the BPU call and the decoding in two threads of one
process. It did not run in parallel:

- `pyeasy_dnn` `forward()` holds the Python GIL for its whole run. A busy
  second thread ran at 9% of its normal speed during `forward()`, and
  `forward()` itself went from 8.2 ms to 11 ms.
- With message building and the browser view in the second thread, the BPU
  step stretched from 8 to 45 ms, and latency reached about 90 ms.

Now the BPU stage and the CPU stage are separate processes (`multiprocessing`,
spawn), and the data goes through 3 shared-memory slots of 5.7 MB:

1. The BPU process takes the newest frame (older ones are counted as skipped),
   waits for a free slot, runs `forward()`.
2. It copies the raw outputs and the frame into the slot (1.7 ms; the
   `forward()` output buffers are reused by the next call, so they must be
   copied) and sends the slot number to the decode process.
3. The decode process decodes, publishes, draws the view and returns the slot.

While the decode process works on frame N, the BPU can already run frame N+1.

## Timing

The camera node stamps each frame with ROS time when it is dequeued from
V4L2 (the driver's own timestamp does not advance on this board). That stamp
stays in the message header through the whole pipeline, so every step is
measured on the same clock, from the moment the frame left the camera:

| step | from -> to |
|------|------------|
| receive | camera stamp -> `/image_yolo` message received by the segmenter (includes the camera node's letterbox) |
| wait | received -> BPU starts (waiting for a free slot) |
| bpu | `forward()` |
| copy | outputs and frame into shared memory |
| handover | slot sent -> decode process picks it up |
| decode | decoding, outlines, grasp rectangles, message |
| total | camera stamp -> detections published |

## Results

### 1920x1080, the normal setup

Measured over several minutes with 7 objects on the table, sorter running.
The 5-second log lines are all within about 1 ms of each other.

| measure | value |
|---------|-------|
| detections | 26.7 fps = every camera frame (camera 26.7 fps), 0 skipped |
| receive | 9.7 ms |
| wait | 2.2 ms |
| bpu | 7.9 ms |
| copy | 1.7 ms |
| handover | 1.3 ms |
| decode | 11.6 ms (p95 13.1) |
| **latency camera -> detections** | **34.4 ms** (p95 36-42) |
| BPU busy | 21% |
| decode process busy | 31% |
| objects per frame | 7.0 |

BPU and decoding together take about 21 ms per frame, less than the 37.5 ms
between camera frames. So each frame is finished before the next arrives, and
the BPU and the decoding almost never run at the same time here (overlap
0-1%).

CPU use (`top`, 8 cores):

| process | CPU | memory |
|---------|----:|-------:|
| imx708_cam (capture, letterbox, two image topics) | 100% | 88 MB |
| segmenter_decode | 88-101% | 103 MB |
| sorter | 43-47% | 59 MB |
| segmenter (BPU stage) | 24-26% | 143 MB |
| **total** | about 2.7 of 8 cores | |

The sorter's CPU goes mostly to rclpy reading the detection messages: each
outline point is a Python `Point32` object (about 20 µs each to create on the
A55). For that reason the published outlines are simplified to 1% of the
perimeter, and `/sorter/objects` is published at 10 Hz.

### 960x544, stress test

At 960x544 the camera delivers 56 fps, faster than the decoding can keep up
with. This shows the two stages running in parallel:

| measure | value |
|---------|-------|
| detections | 43.4 fps of 56 camera fps; about 12 frames/s skipped |
| bpu | 8.4 ms |
| decode | 12.2 ms |
| BPU busy / decode busy | 36% / 53% |
| **BPU busy during decode** | **29%** |
| latency camera -> detections | 101 ms (wait 18.9, handover 49) |

The decode process (about 130% CPU, it also publishes and draws the view) is
the limit. Frames wait in the 3 slots for it, which is where the high
latency comes from. With 1 slot fewer the latency would drop, at some cost in
frame rate. For the sorter, 1080p at 26.7 fps and 34 ms is the setup to use.

### Sorter output

With 7 objects on the table (ruler, rpi_case, rdkx5_case, banana, 3 cups):

- 7 tracks; the banana, the rdkx5_case and one cup were cut by the top border
  and correctly marked "at image border"; the other 4 were graspable.
- `next: ruler #1 -> bin D, grasp at (766, 692) px, angle 144 deg` when the
  ruler became stable first, then 50 ms later
  `next: rpi_case #4 -> bin C, grasp at (590, 187) px, angle 49 deg` once the
  rpi_case, which has more free space around it, was stable too. The choice then
  stayed the same for the rest of the run.
- Objects per bin: A 3, B 1, C 2, D 1.

## Run

On the board, with the files in `~/dreamkeeper/ros/` and
`~/dreamkeeper/scripts/` (the segmenter loads `test_seg_offline.py` and
`test_seg_live.py` from `../scripts`):

```bash
source /opt/tros/humble/setup.bash
ros2 launch ~/dreamkeeper/ros/sorter.launch.py
# options: model:=~/models/sorter_v3.bin conf:=0.5 width:=1920 height:=1080 view_port:=8080
```

- Browser view: `http://<board-ip>:8080/` (outlines, classes, frame rate,
  BPU and decode times, latency).
- `ros2 topic echo /sorter/status` for the sorter's decision.
- Stop with Ctrl+C, or from another shell with
  `~/dreamkeeper/scripts/stop_sorter.sh`. All nodes, the decode process
  included, exit cleanly and free `/dev/video8`.

Only one program can open the camera: stop this pipeline before running
`imx708_yolo.launch.py` or the test scripts.

## Not done yet

- Camera intrinsics and hand-eye calibration: grasp points are in pixels, and
  the gripper width check is off.
- The bridge to the FR5 and the safety supervisor. Arm motion will be added
  only after a dry run and an explicit go, with someone at the e-stop.
