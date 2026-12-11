# sorter_v1: custom YOLOv8n-seg on the RDK X5 BPU

Date: 2026-12-08. Board: RDK X5, RDK OS 3.5.0, kernel 6.1.83. Toolchain:
OpenExplorer `ai_toolchain_ubuntu_20_x5_cpu:v1.2.8` (hb_mapper 1.24.3).

## Classes and bins

| id | class      | bin |
|----|------------|-----|
| 0  | cup        | A   |
| 1  | banana     | B   |
| 2  | rpi_case   | C   |
| 3  | rdkx5_case | C   |
| 4  | ruler      | D   |

## Dataset

105 photos from the IMX708 on the arm, 1920x1080, at four arm poses (straight
down at about 250 / 350 / 450 mm above the table, and 350 mm tilted 15 deg).
Objects rearranged by hand between shots; `capture_dataset.py` takes a photo
when the scene is still and has changed. 476 labelled objects (cup 152,
banana 83, rpi_case 86, rdkx5_case 75, ruler 80).

Labels: drafted with `autolabel.py` (YOLO-World + FastSAM boxes, SAM 2 masks,
class from mask shape and colour), corrected by hand with `fix_labels.py`,
every image reviewed. Split: every 7th photo of each pose to validation
(15 photos, 65 objects), the rest to training (90 photos).

## Training (laptop CPU, `train_seg.py`)

YOLOv8n-seg from COCO weights, 100 epochs, 640 px, batch 8, flips both ways,
rotation up to 90 deg, HSV jitter. 1.34 h on a Ryzen 5 7535HS.

Validation (PyTorch, best.pt):

| class      | objects | box mAP50 | box mAP50-95 | mask mAP50 | mask mAP50-95 |
|------------|--------:|----------:|-------------:|-----------:|--------------:|
| cup        | 22      | 1.000     | 0.949        | 1.000      | 0.969         |
| banana     | 11      | 1.000     | 1.000        | 1.000      | 1.000         |
| rpi_case   | 10      | 0.991     | 0.973        | 0.991      | 0.944         |
| rdkx5_case | 12      | 1.000     | 0.893        | 1.000      | 0.887         |
| ruler      | 10      | 1.000     | 0.956        | 1.000      | 0.853         |
| **all**    | 65      | **0.998** | **0.954**    | **0.998**  | **0.930**     |

## Conversion to the BPU

    python export_monkey_patch.py --pt sorter_v1.pt          # rdk_model_zoo: NHWC heads, opset 11
    python pad_cls_onnx.py sorter_v1.onnx sorter_v1_pad8.onnx
    python3 mapper.py --onnx sorter_v1_pad8.onnx --cal-images cal --cal-sample-num 40   # in Docker
    hb_model_modifier sorter_v1_pad8_bayese_640x640_nv12.bin -a Dequantize

Calibration: 40 photos (10 per pose), letterboxed to 640x640 like the camera
node. INT8 output cosine similarity versus the float ONNX: 0.983 to 0.9999.

**Pitfall: class count not a multiple of 8.** The BPU pads int32 outputs to a
multiple of 8 channels (5 classes: valid shape (1,80,80,5), aligned shape
(1,80,80,8)). The Python API (`hobot_dnn.pyeasy_dnn`) copies only the valid
number of bytes from the padded memory, so the class scores came back
scrambled (every detection "ruler", confidence 0.50). COCO models never show
this because 80 is a multiple of 8. `pad_cls_onnx.py` widens the three class
convs to 8 channels (zero weights, bias -20, so the extra channels never
fire); the decoder uses the first 5. Valid and aligned shape are then equal.

## Board results

`hrt_model_exec perf`, model `sorter_v1.bin` (no dequantize nodes):

| threads | latency per frame | throughput |
|--------:|------------------:|-----------:|
| 1       | 6.1 ms            | 162 FPS    |
| 2       | 9.9 ms            | 200 FPS    |

For comparison, the stock `yolov8_seg_640x640_nv12.bin` from the board image:
13.0 ms, 77 FPS (1 thread).

`test_seg_offline.py --classes sorter` on all 105 photos (JPEG -> NV12 ->
letterbox -> BPU -> CPU decode): BPU forward 6.2 ms (Python API); decode,
masks, outlines and grasp rectangles on the CPU 8.1 ms mean (see "CPU decode"
below). A detection counts as correct when its centre
lies on a labelled object of the same class. Confidence threshold 0.5:

| class      | labelled | found | extra |
|------------|---------:|------:|------:|
| cup        | 152      | 152   | 2     |
| banana     | 83       | 83    | 0     |
| rpi_case   | 86       | 86    | 0     |
| rdkx5_case | 75       | 73    | 1     |
| ruler      | 80       | 80    | 2     |

Validation photos only (not used in training): 64 of 65 objects found, no
extra detections. All 2 misses and 5 extras are objects cut by the image
border or outside the paper work area; the sorter ignores that region.

The full set includes the 90 training photos, so its numbers are optimistic;
the validation numbers are the fair ones. Next: a test on new arrangements
with the live camera.

## CPU decode

The first decoder needed 35-43 ms per frame on the X5's Cortex-A55 cores,
6x the BPU time. Measured on the board, 8 photos with 4.25 objects each on
average (mean per frame):

| step                                                    | before   | after   |
|---------------------------------------------------------|---------:|--------:|
| read the outputs (old: + dequantise all to float)       | 10.2 ms  | 1.5 ms  |
| class threshold, boxes (DFL), NMS, masks                | 20.5 ms  | 5.2 ms  |
| outlines and grasp rectangles                           | 3.0 ms   | 1.2 ms  |
| **total**                                               | **33.7 ms** | **7.8 ms** |

Over all 105 photos (`test_seg_offline.py`, same timing points): 35-43 ms
before (varies between runs), 8.1 ms after.

What changed (`decode()` in `scripts/test_seg_offline.py`):
- class scores are compared as raw integers against per-channel thresholds
  (`v > floor(thr / scale)`), and the "any class above" test reads each 8
  bools as one 64-bit word; only the cells that pass are dequantised;
- boxes (DFL) for all three strides in one pass; one batched NMS call;
- each mask only inside its box: the 160x160 prototypes are cropped to the
  box plus one cell, multiplied with the coefficients, scaled x4 and cut at
  logit 0 (as Ultralytics does), so no sigmoid and no full-size images;
- masks stay inside the image part of the letterbox; outlines are traced on
  the box-sized mask.

Check against the old decoder on the same BPU outputs (105 photos, 488
objects): same objects, classes and confidences; mask IoU 0.97 mean (the
sigmoid-before-upscaling of the old code moved edges by about 1 px). With the
stock COCO model on the A2 frames the detections are identical as well.
Grasp width changes by more than 10 px only for mugs, whose round body makes
the minimum-area rectangle unstable; the cup grasp needs its own rule.

Per frame now: BPU 6.2 ms + CPU 8.1 ms = 14.3 ms in sequence (70 FPS). In
the live node the two can run in parallel (BPU on frame n+1 while the CPU
decodes frame n), so the camera's frame rate becomes the limit.

## Live camera test

`scripts/test_seg_live.py` on the RDK X5: IMX708 at 1920x1080 (V4L2 NV12),
letterbox, BPU, decode with masks, outlines and grasp rectangles, for every
frame; a browser view (MJPEG) on port 8080. Arm still at pose 2 (straight
down, about 350 mm), confidence threshold 0.5. Objects rearranged by hand;
a scene was recorded each time it had been still for 1.5 s. (No banana was
available for this test.)

Speed, 4372 frames in 211 s:

| step                               | mean    | p95     |
|------------------------------------|--------:|--------:|
| letterbox (CPU, 1920x1080 -> 640)  | 6.0 ms  | 6.4 ms  |
| BPU forward                        | 6.2 ms  | 6.4 ms  |
| CPU decode, masks, grasp rectangles| 8.1 ms  | 10.2 ms |
| **processing per frame**           | **20.3 ms** |     |
| waiting for the next camera frame  | 27.4 ms | 28.0 ms |

20.7 FPS, no dropped frames: the camera delivers about 20.7 frames per second
at 1920x1080, so the camera, not the pipeline, sets the rate (processing
takes 20.3 of the 48 ms frame period).

Accuracy (checked by eye on every recorded scene):

| scenes | content | detections | correct | same objects in every still frame |
|--------|---------|-----------:|--------:|-----------------------------------|
| 1-15   | cups, both cases, ruler; touching, standing and flat cases | 66 | 66 | 100 % of frames in every scene |
| 16-20  | the same plus distractors (phone in a green case, pens, a cork square) | 34 | real objects all correct; 4 kinds of false detection | 55 % on average (lowest 21 %) |

False detections with distractors: phone in a green case as "banana"
(0.77-0.83), a pen as "rdkx5_case" (about 0.75), a marker as "ruler"
(0.54-0.80), a cork square as "rpi_case" (flickering). Their confidences
overlap those of real objects, so a higher threshold does not help: the
training set had no objects outside the five classes. Fix: a capture round
with distractors on the table (labelled as background), then retrain.

Sensor timing: the V4L2 buffers of this camera path carry a fixed timestamp
(it does not change between frames), so the sensor-to-result latency cannot
be read from the driver; to be measured another way.

## sorter_v2: trained with distractors

To stop the false detections, 40 more photos were taken at pose 2 with
non-sorting objects on the table (phone in a green case, pens, cork cubes,
headphones, a mouse, a pouch, a book, a glasses case), mixed with the sorting
objects; 3 photos with a hand in view were deleted, 37 kept (6 of them show
only distractors). Labels: `prelabel.py` with sorter_v1 as pre-labeller, every
distractor detection removed by hand (`fixes_d2.json`, `fix_labels.py`), so
distractors are background. sorter_v2 = sorter_v1 fine-tuned for 60 epochs
on all 142 photos (1.3 h on the laptop CPU). Validation (20 photos, 5 with
distractors): box mAP50 0.997, mask mAP50 0.997, mask mAP50-95 0.924.

Conversion as for v1 (padding to 8 class channels, 50 calibration photos);
INT8 output cosine similarity 0.974-0.9997. BPU: 6.1 ms, 164 FPS (1 thread),
202 FPS (2 threads).

Test on the board (`test_seg_offline.py`, confidence 0.5) with 24 scenes no
model was trained on: the 19 live-test scenes and the 5 distractor photos of
the validation set. 92 real objects in total:

| scenes                          | real objects | v1 found | v1 extra | v2 found | v2 false |
|---------------------------------|-------------:|---------:|---------:|---------:|---------:|
| 15 live scenes, no distractors  | 66           | 66       | 0        | 66       | 0        |
| 4 live scenes with distractors  | 16           | 16       | 12       | 16       | 0        |
| 5 validation photos with distractors | 10      | 10       | 11       | 9        | 1        |

(v1 "extra" = detections beyond the real objects, counted on the board.) v2 misses one cup cut by the image border (d2_004) and takes a black pouch
for an RDK X5 case once (the pouch is in no training photo). Confidence on the
real objects also rose (RDK X5 case 0.93-0.98, was partly 0.7-0.8).

### Live test with sorter_v2 on the bare table

Same setup as the first live test, but without the white paper: the objects
lie directly on the slotted aluminium table, a background that is in no
training photo; distractors (phone, mouse, cork cubes) mixed in; the banana
is back. 11223 frames in 557 s = 20.1 FPS, no dropped frames; BPU 6.1 ms,
CPU decode 9.5 ms, letterbox 6.0 ms per frame.

19 recorded scenes (one with a hand in view deleted), 101 real objects:

| class        | found / present | notes |
|--------------|----------------:|-------|
| banana       | 18 / 18 | |
| rpi_case     | 19 / 19 | |
| rdkx5_case   | 16 / 16 | |
| ruler        | 16 / 16 | |
| cup          | 23 / 32 | missed: 4 fully visible (dark cups on the grey stripes), 5 cut by the image border |
| distractors  | 0 false detections | phone, mouse, cork cubes |

The cups were only ever trained on white paper; on the aluminium the dark
cups lose contrast. Either the sorting area keeps the white paper (66/66 in
the first live test), or a short capture round on the bare table is added.

## sorter_v3: photos on the bare table

The demo runs on the bare aluminium table, so 35 more photos were taken there
at pose 2: the sorting objects, a white mug, and non-sorting objects (mouse,
cork cubes). 6 photos with a hand in view were deleted, 29 kept.

Pre-labelled with sorter_v2 (`prelabel.py`). Two problems showed up:

- sorter_v2 never found the white mug (0 of 14 photos);
- its cup outlines often ran along the dark grooves of the rails.

YOLO-World (`yolov8l-worldv2`, prompts "mug" and "cup") found every missed
cup. Those boxes and the worst outlines were segmented again with SAM 2
(`fixes_t2.json`, `fix_labels.py`). The result: 133 objects (cup 69, banana 23,
rpi_case 14, rdkx5_case 12, ruler 15). The mouse and the cork cubes stay
background.

Mostly outside the picture, and left unlabelled:

- the rpi_case box lying flat at the top-right image edge in 6 photos (its
  large faces are maroon, its narrow sides white);
- a thin strip of an RDK X5 case at the edge in 4 photos.

They stay unlabelled for now. A case lying flat is too wide for the gripper
anyway, and v3 still detects the fully visible flat rpi_case box (0.70-0.90 in
the live test below).

**Training.** sorter_v3 = sorter_v2 fine-tuned for 60 epochs on 171 photos
(147 train, 24 validation), 0.76 h on the laptop CPU. Validation: box mAP50
0.999, mask mAP50 0.999, mask mAP50-95 0.902.

**Conversion.** `scripts/convert_sorter.sh` does all four steps above. It used
60 calibration photos (the 50 of v2 plus 10 bare-table photos). INT8 output
cosine similarity: 0.975-0.9996.

| threads | latency per frame | throughput |
|--------:|------------------:|-----------:|
| 1       | 6.0 ms            | 165 FPS    |
| 2       | 9.8 ms            | 203 FPS    |

**Board test on the bare table** (`test_seg_offline.py`, confidence 0.5). The
19 scenes of the sorter_v2 live test, which no model was trained on, hold 101
real objects:

| class      | present | v2 found | v3 found |
|------------|--------:|---------:|---------:|
| cup        | 32      | 20       | 31       |
| banana     | 18      | 18       | 18       |
| rpi_case   | 19      | 19       | 19       |
| rdkx5_case | 16      | 16       | 16       |
| ruler      | 16      | 16       | 16       |
| false detections | - | 0      | 0        |

The one cup v3 misses scores 0.40: a black mug touching the RDK X5 case. The
mouse is the closest call. The float model on the laptop calls it a cup at
0.79-0.83 in two scenes. The INT8 model on the board scores it 0.26 in one of
them and does not detect it in the other.

**Paper scenes.** On the 24 test scenes on white paper (see sorter_v2), v3
adds 5 false cups at the extreme bottom-left image corner. There the black
cable shows as a dark arc at the paper edge. Two real cups also drop just
below 0.5 (0.41, 0.47). The demo does not use the paper, and the sorter will
ignore objects touching the image border anyway, since those cannot be
grasped from the current view.

### Live test with sorter_v3 on the bare table

Setup as in the sorter_v2 live test, with `--conf 0.5`, for 10 minutes:

- 11896 frames in 600 s = 19.8 FPS, no dropped frames;
- per frame: letterbox 6.0 ms, BPU 6.1 ms (p95 6.4), CPU decode 10.3 ms (p95 11.5).

The scenes held the white mug and two dark mugs, the mouse at different
angles (several times right next to a mug), and cork cubes. 7 still scenes were
saved; 2 of them show a hand and were deleted.

In all 5 kept scenes, every sorting object fully inside the image was found:

| scene | objects found                         | not found                          |
|-------|---------------------------------------|------------------------------------|
| 001   | 2 cups, banana, ruler, both cases     | -                                  |
| 002   | 2 cups, banana, both cases            | -                                  |
| 003   | 2 cups, banana, ruler, both cases     | -                                  |
| 004   | 3 cups (incl. white mug), ruler, both cases | banana cut by the top border |
| 007   | 3 cups (incl. white mug), banana cut by the border, ruler, both cases | - |

- **White mug:** found in every scene (0.67-0.75). sorter_v2 never found it.
- **Mouse:** not called a cup in any saved scene. In the 5-second status
  lines (119 samples), a fourth cup appeared once, during a scene with three
  cups and the mouse. That scene's snapshot agreed in 95% of its still
  frames, so the mouse, or the banana cut by the border, is occasionally a cup
  in single frames.
- **Consequence for the sorter:** it should only act on objects that stay the
  same over several frames.

The table shows which objects each scene's snapshot contained. The
same_objects_share value in the snapshot JSON gives how stable each set was
over the still window.
