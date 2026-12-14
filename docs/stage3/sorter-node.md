# ROS 2 sorter pipeline (dry run)

Date: 2026-12-11. Board: RDK X5 (8x Cortex-A55, 4 GB), RDK OS 3.5.0, ROS 2
Humble with TogetheROS. Model: sorter_v3 (see [sorter-v1-model.md](sorter-v1-model.md)).

The pipeline finds the sorting objects, tracks them, places them on the table
in the arm's base frame (mm), and decides which one to pick next and where to
grasp it. **It does not move the arm**: `fr5_state` only reads the arm's
state, and the sorter only logs and publishes what it would do.

## Nodes and topics

```
imx708_cam ──/image_raw (1920x1080 NV12)
           └─/image_yolo (640x640 NV12, letterboxed)──> segmenter ──┐
                                                    (BPU process)   │ shared memory
                                                                    v
                                     /perception/detections <── segmenter_decode
                                                │               (CPU process, browser view :8080)
                                                v
         fr5_state ──/fr5/state (20 Hz)──>  sorter ──> /sorter/objects (10 Hz)
         (read only)                               └─> /sorter/status  (2 Hz, JSON)
```

| node | file | does |
|------|------|------|
| `imx708_cam` | `ros/imx708_cam_node.py` | V4L2 capture, stamps each frame when it is dequeued, letterboxes a 640x640 copy for the model |
| `segmenter` | `ros/segmenter_node.py` | newest frame -> `forward()` on the BPU -> copies the outputs and the frame into a shared-memory slot |
| `segmenter_decode` | same file, worker process | decodes boxes and masks, outlines, grasp rectangles; publishes; serves the browser view; logs timing |
| `fr5_state` | `ros/fr5_state_node.py` | reads the arm state (read only): flange pose, joints, speed, errors, e-stop; publishes `/fr5/state` (JSON), `/fr5/flange_pose`, `/fr5/joint_states` |
| `sorter` | `ros/sorter_node.py` | tracks objects over frames, assigns bins, places them on the table (mm), plans a grasp for each (`scripts/grasp_plan.py`), picks the next object |

`/perception/detections` (`ai_msgs/PerceptionTargets`), one target per object,
in camera pixels:

- `type` = class, `rois[0]` = box, `points[0]` = outline (type `contour`,
  simplified to 1% of its perimeter);
- attributes `conf`, `centre_x`, `centre_y`, `length_px`, `width_px`,
  `angle_deg` (grasp across the short side), `area_px`, `mean_y` (mean
  brightness inside the mask, 0-255);
- cups also `body_x`, `body_y`, `body_r`: the largest circle inside the mask,
  which is the mug body without its handle;
- `perfs[]`: one entry per step (receive, wait, bpu, copy, handover, decode,
  total), each with its start and end time.

`/sorter/objects` (`PerceptionTargets`): one target per tracked object with
`track_id` and the attributes `bin`, `stable`, `graspable`, `seen`, `next`,
`grasp_x`, `grasp_y`, `grasp_angle_deg` (pixels). Objects with a position
also have `base_x`, `base_y`, `base_z_top`, `base_length`, `base_width`,
`base_yaw_deg` (direction of the long side) and, for cups, `base_body_r`:
millimetres and degrees in the arm's base frame.

`/sorter/status` (`std_msgs/String`, JSON): `state` (`dry run` or
`waiting for detections`), `detections_hz`, the arm state, the object list
(with `why_not` reasons and `base_mm`), `next` and the number of objects per
bin.

## Sorter logic

| step | rule | parameter (default) |
|------|------|---------------------|
| match | each detection to the track with the highest box IoU | `match_iou` (0.3) |
| class | confidence-weighted vote over the track's detections | - |
| stable | seen in at least 8 of the last 10 frames, centre moved less than 15 px (cups: the centre of the mug body, as the handle makes the outline's rectangle jump by up to 15 px) | `stable_frames` (8), `window` (10), `max_move_px` (15) |
| drop | track not seen for 0.5 s | `lost_s` (0.5) |
| not graspable | not stable; within 10 px of the image border; no position (no fresh arm pose, arm moving or in error, not calibrated); cases or ruler wider than their class limit (see Checks) | `border_px` (10), `max_width_mm` (cases 45, ruler 28) |
| position | footprint on the table from the outline, the arm pose and the class height (see below) | `heights_mm`, `cup_dark_height_mm` (70), `cup_dark_max_y` (90), `board_thickness_mm` (5) |
| grasp | where the fingers go, which way they close, how deep, and the flange pose (see Grasp plans); no clear grasp -> not graspable | `tcp_length_mm` (128.6), `gripper_open_mm` (40), `jaw_flange_deg` (-45), `finger_length_mm` (30), `finger_thickness_mm` (5), `finger_width_mm` (20), `gripper_body_r_mm` (30.5), `grasp_margin_mm` (3) |
| next object | graspable object with the most free space around its box; ties go to the higher confidence. The current choice stays while it is graspable, unless another has 40 px more free space | `switch_margin_px` (40) |

Bins: cup -> A, banana -> B, rpi_case and rdkx5_case -> C, ruler -> D.

## Positions on the table

With the camera calibration ([camera-calibration.md](camera-calibration.md),
`config/`) and the arm's flange pose, a pixel becomes a ray in the base frame
(`scripts/camera_model.py`). The sorter computes positions only for stable
objects, at 10 Hz. It uses the arm pose only if the state is fresh, the arm
reports no error, and the arm came to rest at least 0.1 s before the frame
was taken.

**Footprint.** An object seen from above shows its top. Away from the image
centre it also shows the side facing the centre, so its outline is wider
than the object. The outline is projected twice:

- onto the plane of the object's top: the top face lands in the right place,
  the side spills towards the camera;
- onto the table: the base lands in the right place, the top spills outwards.

For an upright object the two spills lie on opposite sides, so the overlap of
the two projections is the footprint. From it come the centre, length, width
and direction. For cups, the position is the largest circle inside the
footprint: the mug body without its handle.

On a synthetic 25 x 94 x 66 mm box (the case standing on its edge), the
footprint is 25.3 mm wide, centre within 0.2 mm. That holds below the camera,
150 mm off-centre and with the camera tilted 20°. Projected onto the top plane
only, the same box measures 28-38 mm wide, so the cases would have been
rejected as too wide.

**Heights** (top above the table, measured):

| object | as sorted | height |
|---|---|---:|
| white mug | standing | 95 mm |
| dark mugs | standing | 70 mm |
| banana | lying | 35 mm |
| Raspberry Pi case | standing on its edge | 63 mm |
| RDK X5 case | standing on its edge | 70 mm |
| folded ruler | lying flat | 34 mm |

The table is 5 mm below the calibration board's surface (board with plate):
z = -5.7 mm. Both mugs are class `cup`. The segmenter publishes the mean
brightness inside each mask, and a cup whose median brightness over the track
is at most 90 counts as dark (70 mm). With one height for both, a mug 150 mm
off-centre would be placed about 15 mm wrong. Measured brightness: dark mug
24-34, a second, lighter dark cup 53-59, Raspberry Pi case 128-139, ruler
139-145, banana 130-136. The white mug was not on the table in either test, so
the threshold of 90 is not yet checked against it.

### Checks

- **Live calibration check** (`scripts/check_calib_live.py`, the board still
  where it lay during the calibration): live frame and live arm pose put the
  board corners 0.72 mm from their calibrated position on average, 1.19 mm
  at worst. The pose was one the calibration never saw.
- **Same objects, different arm poses** (`scripts/check_positions.py`; the
  objects do not move, the arm is moved by hand; spread = largest distance of
  one pose's position from the object's mean).

  Second run, all objects fully in view, both cases standing on their edge.
  4 poses: flange height 348 and 553 mm, flange yaw turned 8°, tilted 14°:

  | object | poses | spread | width (real) | graspable |
  |---|---:|---:|---|---|
  | dark mug | 3 | 4.0 mm | 70-73 mm, body r 30-33 mm | 3/3 |
  | second dark cup | 3 | 1.4 mm | 68-71 mm, body r 29-31 mm | 3/3 |
  | banana | 4 | 3.2 mm | 83-88 mm | 4/4 |
  | ruler | 4 | 1.2 mm | 21-24 mm (20) | 4/4 |
  | RDK X5 case | 2 | 0.9 mm | 22-24 mm (25) | 2/2 |
  | Raspberry Pi case | 3 | 3.4 mm | 30-42 mm (25) | 0/3 with the old 28 mm limit |

  At the lowest pose only three objects were in the image. First run (4
  poses, flange height 311-493 mm, tilted up to 39°): the fully visible mug
  stayed within 1.8 mm, but the ruler (28 mm) and a flat RDK X5 case (14 mm)
  were cut by the image border in some poses. The sorter never picks objects
  at the border, and `check_positions.py` now leaves them out too.
- **Width limits.** The standing Raspberry Pi case (25 mm) read 29-33 mm in
  every frame at a fixed pose (42 mm once, from the highest pose), while the
  ruler and the RDK X5 case read within 1-3 mm of their real width. With a
  single limit of 28 mm (the gripper then opened 30 mm) the case was never
  graspable. The check only has to tell how an object stands, so each class
  now has its own limit halfway between the side the gripper holds and the
  next side up: cases 45 mm (25 mm standing, 63-67 mm lying flat), ruler
  28 mm (20 mm lying flat, 34 mm on its side). The RDK X5 case lying flat
  measured 67 mm and is still rejected. With the fingers opening 40 mm the
  case has 7.5 mm of room per side, well above the 1-4 mm position spread.

### Arm state

- **CPU.** The Fairino SDK by default asks the controller for 73 state fields
  every 8 ms and decodes each packet in Python. That took a full A55 core
  (97%). `fr5_state` asks for the 17 fields it uses every 40 ms (the SDK's
  `SetRobotRealtimeStateConfig`, the stream subscription of this client):
  15%.
- **One client.** The controller serves the state stream to one client at a
  time. A second connection got no state ("CNDE config timeout"). While the
  pipeline runs, `capture_calib.py` and `fr5_read_state.py` get no live state.
- **Lost route.** The board reaches the controller through a temporary
  address and route on eth0 (`scripts/arm_route.sh`). These are lost when the
  Ethernet link drops; it happened once during testing. Each failed SDK
  connection then left threads behind that kept retrying (29 threads, a full
  core). Now:
  - the node creates no SDK connection while the controller does not answer
    (TCP check, 1 s);
  - when the state stops updating for 3 s, the node exits and the launch file
    restarts it.

  Tested by removing the route for 15 s. Meanwhile the node published
  nothing, so the sorter reported "no arm pose". About 10 s after the route
  came back the state was fresh again, at 15% CPU and no extra threads.
- **Standing still.** The controller's TCP speed is noisy while the arm
  stands still: over 30 s at rest, median 0.22 mm/s, at most 0.77 mm/s, while
  the flange pose stayed within 0.005 mm. With a 0.5 mm/s limit, "still"
  dropped about once a second, and every drop made the sorter forget all
  positions until the arm had been still again. The limit is now 2 mm/s, and
  a slow drift is caught by the pose check (0.2 mm or 0.1° since the arm came
  to rest). After the change: no drop in 30 s.
- **A steady choice.** The next object still changed 40-95 times a minute.
  The mug's outline rectangle grows and shrinks with its handle, so its
  centre jumped up to 15 px between frames and the mug kept failing the
  "moved less than 15 px" test. The mug body's centre stays within 3 px and
  is now used for cups. With that, and with the current choice kept unless
  another object has clearly more free space, the next object stayed the same
  for 60 s at rest.

## Grasp plans

`scripts/grasp_plan.py`, called by the sorter for every graspable object,
works out where the fingers go, which way they close and how deep, in the
base frame. Nothing is sent to the arm. The plan is in `/sorter/status`
(`grasp`), in `/sorter/objects` (`pick_x`, `pick_y`, `pick_z`, `pick_jaw_deg`,
`pick_rz_deg`) and in the "next" log line.

The Jodell EPG40-050 sits straight on the flange (measured 2026-12-11): a
35 x 50 x 85 mm box, fingertips 128.6 mm from the flange face (120 mm by
ruler; 128.6 mm from the fingertip height with the arm, see Gripper check),
fingers 5 mm thick that open 40 mm and reach about 30 mm below the box. Seen
from above with the flange pointing down, the fingers close sideways to the
camera: along -45° in the flange frame (the camera sits at -135°, 34 mm below
the flange face, so 94 mm above the fingertips).

| object | rule | where | jaws | fingertips |
|---|---|---|---|---|
| Raspberry Pi case, RDK X5 case | across | footprint centre | across the long side | 20 mm below the top |
| folded ruler | across | footprint centre | across the long side | 17 mm below the top (half its height) |
| mug | rim | on the rim, one finger inside the mug | radial | 20 mm below the rim |
| banana | stem | on the stalk | across the stalk | 15 mm above the table |

- **Mug.** The rim is the body circle less half the wall (5 mm). The handle
  is the footprint point farthest from the body centre, if it lies more than
  8 mm outside the body circle; places within 60° of it are skipped. Of the
  places round the rim (every 15°), the first that is clear, least wrist turn
  first. The rim grasp tolerates about 10 mm of error across the wall: the
  wall only has to lie between the open fingers.
- **Banana.** The outline is projected onto a plane 15 mm above the table:
  the stalk lies low, and the footprint (made for upright objects) would cut a
  thin, low stalk away. That outline is opened with a disc 22 mm wide; what
  the opening removes is narrower than 22 mm, and its largest piece is the
  stalk (the blossom end is shorter). On the stalk, counting from the banana
  body, the first place where the finger pads stay clear of the banana. A
  first version sliced the banana across its main axis; the real banana is
  curved so much (its outline spans 156 x 154 mm) that the slices cut its ends
  at a slant, and no stalk was found.
- **Clearance**, against every object the camera sees (objects not yet stable
  by their outline on the table, which covers their footprint):
  - each finger (5 mm along the jaws, 20 mm across, plus 3 mm) must not touch
    an object whose top is above the fingertips;
  - the gripper body (a disc of 30.5 mm radius, half the diagonal of its
    35 x 50 mm section, so it does not matter which way the box is turned;
    30 mm above the fingertips; plus 3 mm) must not touch an object whose top
    reaches it;
  - the camera (a disc of 25 mm radius round its calibrated position, its
    lowest point taken 10 mm below the camera centre, plus 3 mm) must not
    touch an object whose top reaches it. On the banana's stalk the camera
    comes down to 91 mm above the table, about the white mug's height. Of
    the two wrist angles that line the jaws up (180° apart, the camera on
    opposite sides), the other one is used if the camera would touch
    something;
  - the outer finger on the mug and both fingers on the stalk must not touch
    the handle or the banana body.

  An object without a clear grasp is not graspable (for example "fingers
  would touch rpi_case #2"). Things that are not one of the five classes are
  not seen: keep them away from the objects.
- **Jaw gap.** The cases leave 7.5 mm per side (40 mm jaws, 25 mm case), the
  ruler 10 mm.
- **Wrist.** The flange points straight down (rx 180°, ry 0°), rz = jaw
  direction - 45° or that + 180° (the jaws are symmetric), whichever is
  nearer the current rz. Checked with the calibration's pose convention: the
  jaws come out in the planned direction, the camera at 90° to them.
- **Flange pose** = fingertips + 128.6 mm straight up (`tcp_length_mm`),
  rx 180°, ry 0°, rz as above; the approach starts 80 mm above the
  fingertip position. Tool 19 on the controller (x 130, y -130, z 140 mm, rx -4°, ry 60°,
  rz -47°) does not fit a gripper straight on the flange and is not used. The
  state stream reports work object 1 as (100, 200, 300, 10°, 20°, 30°)
  although it reads as zero by number: the arm bridge will set its frames
  explicitly.

Tests: `python3 scripts/grasp_plan.py` (synthetic scene: a standing case;
neighbours 28, 38 and 60 mm away; a low neighbour; a mug with a handle; a
curved banana with a 32 mm stalk; a white mug where the camera would be, then
one on each side). The camera's position from the flange angle was checked
against the full flange-camera transform of the calibration (difference
below 1e-13 mm). With the real heights the camera clears everything: at the
lowest grasp (banana stalk, fingertips 15 mm up) its lowest point is about
99 mm above the table, the white mug is 95 mm; the test uses a taller mug.
Live, 2026-12-11, flange at z 411 mm pointing down, the sorter's own plans
(fingertips and flange in base mm; flange z with the 128.6 mm length):

| object | grasp | fingertips | jaws | flange (x, y, z, rz) | wrist turn |
|---|---|---|---|---|---|
| dark mug #1 | rim | (-366.4, -158.1, 44.3) | radial, 90° | (-366.4, -158.1, 172.9, 45°) | 1° |
| dark mug #4 | rim | (-240.5, -130.2, 44.3) | radial, 90° | (-240.5, -130.2, 172.9, 45°) | 1° |
| Raspberry Pi case | across | (-371.2, 67.5, 37.3) | 92° | (-371.2, 67.5, 165.9, 47°) | 2° |
| RDK X5 case | across | (-321.2, 21.1, 44.3) | 85° | (-321.2, 21.1, 172.9, 40°) | 6° |
| ruler | across | (-357.6, 192.8, 11.3) | 63° | (-357.6, 192.8, 139.9, 18°) | 27° |
| banana | stem | (-345.3, -68.7, 9.3) | 116°, across the stalk | (-345.3, -68.7, 137.9, 70°) | 25° |

Time on the A55: planning all objects took 158 ms per cycle at first (the
stalk search, an opening with a 45 px disc). Two distance transforms instead
of the disc, a 1 mm grid for the stalk and a quick check that skips objects
far from the gripper brought it to 23 ms. A plan is reused for 0.5 s while
the arm stays at rest (at once anew after it moved); the planning now costs
about 7% of a core. The arm bridge will plan again just before it acts.

With grasps, the sorter took 97% of a core (6 objects). Most of it was the
footprints: every stable object's, 10 times a second, although nothing moves
while the arm rests. They are now reused for 0.5 s while the arm stays at rest
(at once anew after it moved or when a cup's height class changes), and the
largest inscribed circle is computed for cups only: 61%.

### Gripper check

`scripts/check_grasp.py` compares a plan with the real gripper. It only
reads: the operator moves the arm with the pendant. 2026-12-11, on the folded
ruler (plan from the flange at z 411 mm):

1. The open fingers lowered around the ruler with the pendant, lined up
   across it by eye, a few mm above the table, touching nothing. Jaw
   direction against the plan, three tries: -0.3°, -0.9°, +1.8°. The jaws
   close along -45° in the flange frame, as assumed.
2. At that rest (flange 144.8 mm, tilted 2.5°) the fingertips measured
   22 mm above the table: the flange-to-fingertip length is 128.6 mm
   (±1 mm per mm of the reading), not the 120 mm measured on the gripper
   alone. `--tip-height` works it out.
3. The wrist turned half a turn (-177°) and the fingers centred on the ruler
   again. From the two rests: the gripper centre sits 0.7 mm from the flange
   axis along its jaws, so it is on the axis. The ruler's centre line was
   3.7 mm across from the plan's: the plan, made from 411 mm up, is a few mm
   off, so the bridge should plan again from a closer view straight above
   the object.

```bash
python3 scripts/check_grasp.py --plan=-357.6,192.8,11.3,63.4 --tip-height 22
python3 scripts/check_grasp.py --plan=-357.6,192.8,11.3,63.4 \
    --prior=-402.0,205.1,144.8,-179.5,-2.4,17.5 --half-turn
```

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
FR5_IP=<controller ip> LOCAL_IP=<free address in its subnet> ~/dreamkeeper/scripts/arm_route.sh
FR5_IP=<controller ip> ros2 launch ~/dreamkeeper/ros/sorter.launch.py
# options: model:=~/models/sorter_v3.bin conf:=0.5 width:=1920 height:=1080 view_port:=8080
#          arm:=false (no arm state: objects are found, but get no position)
#          heights_mm:=cup:95,banana:35,rpi_case:63,rdkx5_case:70,ruler:34
#          max_width_mm:=rpi_case:45,rdkx5_case:45,ruler:28
#          bridge:=false (no arm bridge; it is a dry run, see arm-bridge.md)
```

The calibration files are read from `~/dreamkeeper/config/`.

- Browser view: `http://<board-ip>:8080/` (outlines, classes, frame rate,
  BPU and decode times, latency).
- `ros2 topic echo /sorter/status` for the sorter's decision (it also
  carries the table height and fingertip length for the bridge).
- `ros2 topic echo /fr5_bridge/plan --once --full-length` for the arm
  bridge's checked pick-and-place steps ([arm-bridge.md](arm-bridge.md)).
- Stop with Ctrl+C, or from another shell with
  `~/dreamkeeper/scripts/stop_sorter.sh`. All nodes, the decode process
  included, exit cleanly and free `/dev/video8`.

Only one program can open the camera: stop this pipeline before running
`imx708_yolo.launch.py` or the test scripts.

CPU with the arm state, positions and grasps (6 objects, 1080p): camera node
100%, decode process about 80%, sorter 61%, BPU stage 25%, fr5_state 15%.

## Not done yet

- Check the dark/white cup brightness threshold (90) with the white mug on
  the table.
- Finger width (20 mm) and the camera's size are assumed. Plan grasps from
  a closer view straight above the object (the high view was 3.7 mm off
  across the ruler).
- Arm bridge: the dry run (steps, checks, IK with the controller) is in
  [arm-bridge.md](arm-bridge.md). Arm motion will be added only after that
  dry run has been reviewed, with an explicit go and someone at the e-stop.
