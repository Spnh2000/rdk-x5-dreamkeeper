# Benchmarks

Measured on the RDK X5 (RDK OS 3.5.0, kernel 6.1.83, TogetheROS Humble
2.5.2, hobot-dnn 3.0.4, BPU runtime 1.24.5) on 2026-12-17, unless noted.
Raw evidence: [benchmark-bpu.log](benchmark-bpu.log) (BPU tools) and
[benchmark-live-segmenter.log](benchmark-live-segmenter.log) (the running
pipeline).

## AI workloads

| Workload | Model and runtime | Input | Rate and latency | Load |
|----------|-------------------|-------|------------------|------|
| Instance segmentation, **BPU** | `sorter_v3.bin`: YOLOv8n-seg trained on this project's photos (5 classes), INT8, built with OpenExplorer 1.2.8 (hb_mapper 1.24.3); run with `hobot_dnn` (pyeasy_dnn) | 640x640 NV12 | **6.0 ms, 165 fps** (`hrt_model_exec perf`, 1 thread, 1000 frames); 8.1 ms per frame in the node (Python API call) | BPU 75 % in the perf test; **20 %** in the live pipeline |
| Live vision pipeline | camera → letterbox → BPU → mask decoding → tracking, positions, grasps | 1920x1080 from the IMX708, letterboxed to 640x640 | **24.3 fps** (median of 128 five-second samples, 23.1–25.0), every camera frame processed (frames were skipped only in the first sample, while starting up); **camera → detections 33 ms** median (p95 66 ms), 42 ms in the 16 samples with an object in view (p95 83 ms) | mask decoding in its own CPU process: busy 10 % (28 % with objects in view) |
| Speech recognition, **CPU** | Vosk 0.3.45 (Kaldi), `vosk-model-small-en-us-0.15`, closed grammar of the command words in `config/voice.json` | 16 kHz mono from a USB microphone | continuous, offline; "stop" acts on the partial result, before the end of the phrase | runs next to the vision pipeline |
| Speech output | clips made on the laptop with Piper (`en_US-lessac-medium`), played by PulseAudio over Bluetooth A2DP | | queue of at most 4 clips; urgent clips (emergency stop, arm error, halted) clear the queue and cut off the clip playing | |

All of these run at the same time on the board during a sorting run: the
segmentation on the BPU, decoding, tracking, positions and grasp planning on
the CPU, the arm state stream, the pick planner with IK checks, the speech
recognition and the speech output. That covers the challenge's "two
concurrent workloads" with room to spare.

Earlier measurements with more detail (CPU load per node, the run with
26.7 fps at 2.7 of 8 cores): [sorter-node.md](sorter-node.md) and
[sorter-v1-model.md](sorter-v1-model.md).

## Proof that the model runs on the BPU

From [benchmark-bpu.log](benchmark-bpu.log):

- `hrt_model_exec model_info`: one model `sorter_v3_pad8_bayese_640x640_nv12`,
  input `HB_DNN_IMG_TYPE_NV12` 1x3x640x640, ten quantised outputs, built
  with model builder 1.24.3, BPU platform 1.3.6, soc `x5`.
- `hrt_model_exec perf`: average latency 6.03 ms, 165.2 fps.
- `hrut_somstatus` during the perf run: `bpu0` at 1000 MHz, ratio 75 %.
- In the live pipeline the segmenter itself reports the BPU busy 20 % at
  24 fps (8.1 ms per frame), see [benchmark-live-segmenter.log](benchmark-live-segmenter.log).

## Sorting with the arm (preliminary)

All pick attempts the robot made between 2026-12-15 and 2026-12-17, taken
from the runner's log (`~/voice_run.log`). These runs were not a planned
benchmark: they include voice tests, pauses and runs the operator stopped.
A planned run of about 20 objects follows; this section will be replaced
by its result.

| Class | Attempts | Sorted | Failed, tried again | Halted |
|-------|---------:|-------:|--------------------:|-------:|
| ruler | 6 | 6 | 0 | 0 |
| rpi_case | 16 | 10 | 5 | 1 |
| banana | 8 | 5 | 2 | 1 |
| cup | 8 | 4 | 3 | 1 |
| rdkx5_case | 7 | 2 | 0 | 5 |
| **all** | **45** | **27 (60 %)** | **10** | **8** |

No object went into a wrong bin. Without the 8 halted attempts (below),
27 of 37 attempts were sorted (73 %). Each failed attempt is followed by
another try from home (up to 3 per object), so the share of objects that
end up in their bin is higher than the share of attempts; the planned run
measures it.

| Count | Outcome | Reason |
|------:|---------|--------|
| 7 | failed, tried again | no new plan for the object from straight above it within 15 s (mostly a weak detection at the edge of the home view) |
| 1 | failed, tried again | gripper closed fully: missed the cup |
| 1 | failed, tried again | banana slipped out of the gripper while lifted |
| 1 | failed, tried again | no plan from the bridge after the operator paused the arm |
| 5 | halted | a software error in the event messages (`Runner.event()`) turned a failure that should have been tried again into a halt; fixed 2026-12-15 |
| 1 | halted | no new plan from straight above, in an older version that did not try again yet |
| 2 | halted | after the operator paused the arm: it was moved by hand during the pause, and a controller error ([1, 32]) on carrying on |

**Grasp position:** each pick plans the grasp twice, from the home view and
again from straight above the object. The two grasp points agree within
3.4 mm (median of 31 picks; 28 of them within 5.7 mm, largest 20.2 mm). The arm
uses the second, closer one. The camera calibration itself places points on
the table with 0.46 mm mean error on held-out views
([camera-calibration.md](camera-calibration.md)).

**Time per object:** median 58 s (32 to 122 s, 27 objects), from the
runner's clock: the time since the previous sorted object or the start of
the run, so it includes failed tries and pauses. The arm moves slowly on purpose: global speed
25 % on the pendant, moves at most 30 % of that, the fingers down at 10 %,
so a long move runs at about 50 to 80 mm/s.

## Against the targets of the Stage 2 proposal

| Metric | Target | Measured |
|--------|--------|----------|
| Segmentation rate on the BPU | ≥ 30 fps | 165 fps for the model; 24 to 27 fps in the pipeline, set by the camera (every frame is processed) |
| Image to arm command | ≤ 100 ms | 33 ms camera → detections (p95 66 ms). The arm only acts on images taken while it stands still, by design |
| Grasp position error | ≤ 10 mm | home view and view from above agree within 3.4 mm (median); 28 of 31 within 5.7 mm, 30 within 10 mm |
| Objects sorted into the correct bin | ≥ 80 % of 20 | preliminary, per attempt: 60 % of all 45, 73 % of the 37 not halted by the fixed bug or the operator; no wrong bin. Per object (up to 3 tries each): the planned 20-object run |
| Time per object | ≤ 20 s | 58 s (median): missed, because the arm runs at a low speed for safety; the vision side takes well under a second |

## Reproduce

On the board, with the pipeline stopped (the BPU test) or running (the live
numbers):

```bash
hrt_model_exec model_info --model_file ~/models/sorter_v3.bin
hrt_model_exec perf --model_file ~/models/sorter_v3.bin --thread_num 1 --frame_count 1000
sudo hrut_somstatus                                    # while perf runs
grep -a "fps (frames in" ~/sorter_boot.log | tail      # live segmenter timing, every 5 s
grep -a -E "^== |sorted \(|failed \(attempt" ~/voice_run.log   # the sorting runs
```
