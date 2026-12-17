# Roadmap: Vision-Guided Desk Sorter

From a working camera + YOLO pipeline on the RDK X5 (Stage 1) to a Fairino
FR5 arm that sorts desk objects into bins (Stage 3 final demo, due
28 December 2026, extended from 15 December). Plan details:
[docs/stage2/](docs/stage2/). State: 2026-12-17.

```mermaid
gantt
  title Robotics Dream Keeper Challenge 2026 Winter
  dateFormat YYYY-MM-DD
  axisFormat %d %b
  section Stage 1 Ignite
  Bring-up, IMX708 driver, YOLO on BPU   :done,   s1, 2026-11-01, 2026-11-10
  section Stage 2 Build
  Concept, hardware facts                :done,   c1, 2026-11-11, 2026-11-17
  Proposal, architecture, plan           :done,   c2, 2026-11-17, 2026-11-26
  section Stage 3 Launch
  M1 perception + arm connection         :done,   w1, 2026-11-27, 2026-12-08
  M2 first object sorted end to end      :done,   w2, 2026-12-04, 2026-12-14
  Voice control, speaker, sorting loop   :done,   w4, 2026-12-14, 2026-12-17
  M3 benchmarks, video, submission       :active, w3, 2026-12-15, 2026-12-28
```

## Milestones

### Stage 1 (1–10 Nov) — done
- [x] Board bring-up: RDK OS 3.5.0, Wi-Fi, SSH
- [x] IMX708 kernel driver ported to the RDK X5 (MIPI CSI-2 + I2C, 56 fps)
- [x] ROS 2 camera node, letterboxed 640x640 input for the BPU
- [x] YOLOv8n on the BPU: 56 detections/s, 7 ms inference, 21 % BPU load

### Stage 2 (11–26 Nov) — done
- [x] Concept: FR5 + Jodell EPG40-050 + wrist camera, desk sorting into 3 bins
- [x] Hardware facts verified on site; RDK X5 and camera mounted on the arm
- [x] [Proposal](docs/stage2/PROPOSAL.md)
- [x] [Architecture](docs/stage2/ARCHITECTURE.md)
- [x] [Engineering plan](docs/stage2/ENGINEERING_PLAN.md): BOM, schedule, risks, repository structure
- [x] [Showcase PR](https://github.com/D-Robotics/Robotics-Dream-Keeper-Challenge-Winter/pull/16) and community post

### M1: perception + arm connection (27 Nov – 8 Dec) — done
- [x] YOLOv8n-seg on the BPU at ≥ 30 fps with masks: 165 fps for the model, 24 fps in the pipeline (every camera frame) ([sorter-v1-model.md](docs/stage3/sorter-v1-model.md), [benchmarks](docs/stage3/benchmarks.md))
- [x] Tracking in the sorter node ([sorter-node.md](docs/stage3/sorter-node.md)). Changed: `ai_msgs` and JSON on `std_msgs/String` instead of custom `sorter_msgs`; a dry run without the arm instead of a mock arm
- [x] Arm session A1: Fairino SDK on the RDK X5: read state, slow linear move, gripper open/close ([motion log](docs/stage3/a1-arm-motion-test.log), [gripper log](docs/stage3/a1-gripper-test.log))
- [x] Arm session A2: survey images of the table for offline tests ([log](docs/stage3/a2-seg-offline-test.log))
- [ ] Repository restructured into `src/`, `launch/`, `config/`, `tests/`. Not done: the flat layout (`ros/`, `scripts/`, `config/`) was kept

### M2: first object sorted end to end (4–14 Dec) — done
- [x] Positions on the table, pick planning with checks and IK, watchdog ([arm-bridge.md](docs/stage3/arm-bridge.md)). Changed: voice control and the browser view instead of a control page
- [x] Arm session A3: lens and hand-eye calibration ([camera-calibration.md](docs/stage3/camera-calibration.md))
- [x] Arm session A4: position accuracy: 0.46 mm mean error on held-out calibration views; grasps from two views agree within 3.4 mm (median)
- [x] Arm session A5: first complete pick and place into the right bin (2026-12-14)

### Added (14–17 Dec) — done
- [x] Sorting loop: the whole table with one command, retries until it is tidy
- [x] Voice control on the board (Vosk command words), started at power-on
- [x] Speech output over a Bluetooth speaker ([speaker.md](docs/stage3/speaker.md))
- [x] RViz view of the robot, the scene and the camera ([rviz-view.md](docs/stage3/rviz-view.md))

### M3: final demo and submission (15–28 Dec)
- [x] Benchmark table: fps, latency, BPU proof, preliminary sorting results ([benchmarks.md](docs/stage3/benchmarks.md))
- [ ] Arm session A6: a planned 20-object run (success rate, time per object)
- [ ] Arm session A7: demo video (3–7 min, ≥ 30 s continuous AI operation)
- [x] Technical documentation: [architecture and interfaces](docs/stage2/ARCHITECTURE.md), [calibration](docs/stage3/camera-calibration.md), [safety, known issues, recovery](docs/stage3/safety-and-recovery.md)
- [ ] Final showcase PR and community post (by 28 Dec)

## Success targets (from the proposal)

| Metric | Target | Measured so far ([benchmarks](docs/stage3/benchmarks.md)) |
|--------|--------|------------------|
| Detection / segmentation rate on the BPU | ≥ 30 fps | 165 fps (model); 24 fps in the pipeline, set by the camera |
| Image-to-arm-command latency | ≤ 100 ms | 33 ms camera → detections (median) |
| Grasp position error | ≤ 10 mm | two views agree within 3.4 mm (median) |
| Objects sorted into the correct bin | ≥ 80 % of 20 | preliminary: 27 of 37 attempts (73 %), no wrong bin; the 20-object run follows |
| Cycle time per object | ≤ 20 s | 58 s (median): missed, the arm runs slowly on purpose |
