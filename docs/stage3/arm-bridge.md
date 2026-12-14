# FR5 arm bridge (dry run)

`ros/fr5_bridge_node.py` turns the sorter's next object into the steps of
one pick-and-place, checks them and publishes them on `/fr5_bridge/plan`.
**Nothing is sent to the arm.** The file has no motion, gripper, mode,
enable, error-reset or configuration call. It asks the controller only to
compute, through `ReadOnlyController`, which refuses every method that is
not on its read-only list before anything goes out:

| allowed | used for |
|---|---|
| `GetInverseKinRef`, `GetInverseKin`, `GetInverseKinHasSolution` | joints for every sampled pose |
| `GetForwardKin` | start check: the controller's kinematics against the arm's reported pose |
| `GetJointSoftLimitDeg` | joint limits |
| `GetGripperConfig` | logged at start |

Checked on the board: `MoveL` through the wrapper raises `PermissionError`
and is never sent.

## Steps

The steps come from `scripts/pick_plan.py`; the flange points straight down
(rx 180°, ry 0°) in every step.

| step | what | speed |
|---|---|---|
| rise | straight up to travel height, if the arm starts lower | 20 % |
| look | camera straight above the object, 333 mm above the table (the calibrated height) | 20 % |
| replan | wait until the arm rests and the sorter has planned the same object again from the closer view | |
| open | gripper open 40 mm | |
| above | fingertips over the grasp point, at travel height, wrist at the grasp's rz | 20 % |
| down | straight down to the grasp point | 5 % |
| close | gripper close | |
| lift | straight up to carry height | 10 % |
| to bin | sideways to the bin at carry height | 20 % |
| lower | straight down to the taught release pose | 10 % |
| release | gripper open | |
| up | straight up to carry height | 10 % |
| home | taught home pose (or the starting view) | 20 % |

Speeds are percent of the FR5's top speed: 100 % is about 480 mm/s
(measured in the first motion test), so 20 % is about 96 mm/s and the
collaborative limit of 250 mm/s is about 50 %. The work cell caps every
step at 30 %.

The look step is there because plans from far up are a few mm off: in the
gripper check the ruler's centre line, planned with the flange at 411 mm
and the ruler 240 mm off to the side, was 3.7 mm off. From the look pose the
object is in the middle of the image, at the height the camera was
calibrated at (0.46 mm mean error).

**Heights.** Sideways moves happen only at two heights:
- travel height (empty gripper): the fingertips clear the tallest object in
  view by 40 mm;
- carry height: the carried object hangs below the fingertips by its grasp
  depth above the table and clears every other object by 40 mm. A banana
  held at the stalk may swing down, so it gets 180 mm more.

Straight-down moves only enter the column the grasp planner already checked
for fingers, gripper body and camera.

## Checks

Before anything could move, every step has to pass:

- **Work cell** (`config/workcell.json`): flange inside the box
  x -750..-100, y -450..450, z 120..600 mm. The fingertips stay at least
  5 mm above the table, and no step is faster than 30 %.
- **Heights**: every sideways move at travel or carry height (see above).
- **Bins**: the object's bin is taught; untaught means not ok.
- **IK, with the controller** (read-only calls). Every MoveL is sampled
  every 20 mm or 5°. Each sample needs a solution next to the previous one
  (`GetInverseKinRef`), at least 3° inside the joint soft limits. No joint
  may jump more than 15° between samples (that would be a wrist flip), and
  |J5| must be at least 5° (wrist singularity).
- **Frames**: at start, forward kinematics of the current joints must give
  the flange pose the state stream reports, within 1 mm. Otherwise the IK
  check is switched off, and so is any tool with a non-zero offset (the IK
  must be the flange's).

Joint soft limits read from the controller: J1 ±175°, J2 -265..85°,
J3 ±160°, J4 -265..85°, J5 ±175°, J6 ±175°. Forward kinematics of the
current joints matched the reported flange pose to 0.002 mm, and inverse
kinematics of that pose gave the same joints back. The read-only calls
answer even while the controller shows an error.

## Dry run, 2026-12-14

The six grasps the sorter planned live on 2026-12-11 (see sorter-node.md,
Grasp plans) went through steps, checks and the controller's IK, starting
from the arm's pose that day. The bins were made up for this test, at
(-200, ±300) and (-550, ±300) mm with the flange at 250 mm:

| object | checks | IK samples | min \|J5\| | joint-limit margin | largest joint step | carry height (fingertips) |
|---|---|---|---|---|---|---|
| dark mug #1 | pass | 68 | 90° | 24° | 7.2° | 154 mm |
| dark mug #4 | pass | 66 | 90° | 7° | 7.2° | 154 mm |
| Raspberry Pi case | pass | 78 | 90° | 20° | 6.3° | 147 mm |
| RDK X5 case | pass | 79 | 90° | 13° | 6.7° | 154 mm |
| ruler | pass | 81 | 90° | 23° | 3.9° | 121 mm |
| banana | pass | 100 | 90° | 15° | 4.8° | 299 mm |

The ruler's plan as the node logs it (flange pose, fingertip height, speed,
IK):

```
plan for ruler #8 -> bin D (DRY RUN, nothing sent): all checks pass
 1 look     MoveL x  -249.2 y   144.8 z  361.7 rz   18.4 | tips  233.1 | 20 % | IK ok, J5 90, step 3 deg, limit margin 31 deg
 2 replan   wait   arm at rest; the sorter plans the same object again (same class, within 30 mm); the steps below use that plan
 3 open     gripper open 40 mm
 4 above    MoveL x  -357.6 y   192.8 z  232.9 rz   18.4 | tips  104.3 | 20 % | IK ok, J5 90, step 4 deg, limit margin 28 deg
 5 down     MoveL x  -357.6 y   192.8 z  139.9 rz   18.4 | tips   11.3 |  5 % | IK ok, J5 90, step 4 deg, limit margin 23 deg
 6 close    gripper close on the ruler
 7 lift     MoveL x  -357.6 y   192.8 z  249.9 rz   18.4 | tips  121.3 | 10 % | IK ok, J5 90, step 4 deg, limit margin 24 deg
 8 to bin   MoveL x  -550.0 y   300.0 z  249.9 rz   18.4 | tips  121.3 | 20 % | IK ok, J5 90, step 3 deg, limit margin 33 deg
 9 release  gripper open 40 mm
10 home     MoveL x  -313.0 y   -98.1 z  424.7 rz  125.2 | tips  296.1 | 20 % | IK ok, J5 90, step 4 deg, limit margin 41 deg
```

The IK check takes about 0.7 s per plan (about 80 XML-RPC calls).

## Teach the poses

The operator jogs the arm with the pendant, flange pointing down, and lets it
rest; `scripts/teach_pose.py` writes the pose to `config/workcell.json`. It
only reads, and needs the arm state, so the pipeline must be running:

```bash
python3 scripts/teach_pose.py home     # the view the sorter starts from
python3 scripts/teach_pose.py bin_A    # fingertips over bin A where the object is let go
python3 scripts/teach_pose.py --show home
```

## Run

The bridge starts with the pipeline (`bridge:=true` by default):

```bash
FR5_IP=<controller ip> ros2 launch ~/dreamkeeper/ros/sorter.launch.py
ros2 topic echo /fr5_bridge/plan --once --full-length
```

It plans when the arm rests and the sorter's next object has a grasp, once
per object and rest. It needs `FR5_IP` for the IK check; without it the plan
is marked "no IK check" and is not ok. While the arm shows an error, the
sorter gives no positions, so there is nothing to plan.

Tests: `python3 scripts/pick_plan.py` covers the look pose on the camera
axis, the rise from a low start, travel and carry heights, an untaught bin,
a bin outside the box, a too-fast step and a sideways move too low.

## Not done yet

- Teach home and bins A-D.
- Decide how the bridge drives the Jodell gripper.
- Execution: the same steps sent to the controller one at a time, each only
  after its checks pass, with the arm stopped at any check failure, error or
  lost state. It will be added only after this dry run has been reviewed,
  run first at low speed, with an explicit go and someone at the e-stop.
