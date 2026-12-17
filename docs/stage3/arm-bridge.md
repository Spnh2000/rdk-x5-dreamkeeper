# FR5 arm bridge: plans, checks and the first picks

Two parts:

- `ros/fr5_bridge_node.py` (runs with the pipeline) turns the sorter's next
  object into the steps of one pick-and-place, checks them and publishes them
  on `/fr5_bridge/plan`. **It sends nothing to the arm.**
- `scripts/pick_run.py` executes one checked plan, step by step, with a
  watchdog. Without `--move` it only shows what it would send.

Neither changes the mode, enables the arm, resets errors or changes a
setting. Motion is run only with an operator at the emergency stop.

## The bridge (read-only)

The bridge file has no motion, gripper, mode, enable, error-reset or
configuration call. It asks the controller only to compute, through
`ReadOnlyController`, which refuses every method that is not on its
read-only list before anything goes out:

| allowed | used for |
|---|---|
| `GetInverseKinRef`, `GetInverseKin`, `GetInverseKinHasSolution` | joints for every sampled pose |
| `GetForwardKin` | start check: the controller's kinematics against the arm's reported pose |
| `GetJointSoftLimitDeg` | joint limits |
| `GetGripperConfig` | logged at start |

Checked on the board: `MoveL` through the wrapper raises `PermissionError`
and is never sent.

A plan is made when the arm rests and the sorter's next object has a grasp,
once per object and rest. `/fr5_bridge/lock` (`{"class"}` or
`{"class", "x", "y"}`) makes it plan for one object instead, so a pick keeps
its object when the view changes. The bridge rereads `config/workcell.json`
when the file changes.

## Steps

The steps come from `scripts/pick_plan.py`; the flange points straight down
(rx 180°, ry 0°) in every step.

| step | what | speed |
|---|---|---|
| rise | straight up to travel height, if the arm starts lower | 20 % |
| look | camera straight above the object, 333 mm above the table (the calibrated height) | 20 % |
| replan | wait until the arm rests and the bridge has planned the same object again from the closer view | |
| open | gripper open (0 %) | |
| above | fingertips over the grasp point, at travel height, wrist at the grasp's rz | 20 % |
| down | straight down to the grasp point | 5 % |
| close | gripper close (100 %), force per class from `config/workcell.json` (default 50 %, banana 80 %, cup 30 %, cases 15 %) | |
| lift | straight up until the carried object clears the others and the bin walls | 10 % |
| to bin | level to the bin | 20 % |
| lower | straight down to the taught release pose | 10 % |
| release | gripper open | |
| up | straight up again | 10 % |
| home | taught home pose | 20 % |

**Speeds** are percent of the FR5's top speed: 100 % is about 1000 mm/s at
global speed 100 % (measured 2026-12-14; an earlier estimate of 480 mm/s, from
the first motion test, was wrong). The pendant's
global speed for automatic mode scales every move: on 2026-12-14 it was
10 %, later 5 %, so a 20 % move ran at about 10 mm/s and the 5 % "down"
move at about 2.5 mm/s. The work cell caps every step at 30 %.

The look step is there because plans from far up are a few mm off: in the
gripper check the ruler's centre line, planned with the flange at 411 mm
and the ruler 240 mm off to the side, was 3.7 mm off. From the look pose the
object is in the middle of the image, at the height the camera was
calibrated at (0.46 mm mean error). In the first pick the grasp moved 1.5 to
2.8 mm between the plan from home and the plan from the look pose.

**Heights.** Sideways moves happen only at two heights:
- travel height (empty gripper): the fingertips clear the tallest object in
  view by 40 mm;
- carry height: the carried object hangs below the fingertips by its grasp
  depth above the table and clears every other object, and the bin walls
  (150 mm, the bins stand on the table), by 40 mm. A banana held at the
  stalk may swing down, so it gets 180 mm more. The arm lifts straight up
  to that height first, so the move to the bin is level.

Straight-down moves only enter the column the grasp planner already checked
for fingers, gripper body and camera.

## When the IK refuses a move

Some moves have free choices that do not matter for the task. When the
controller's IK refuses one, the bridge looks at the first refused move and
varies the matching choice, one at a time (up to 24 plans, about 1 s each):

| refused move | varied |
|---|---|
| side view | its direction round the object: 0, ±45, ±90, ±135, 180°; last: no side view (the height then stays the class height) |
| look | the look pose's wrist turn: 0, 180, ±90° (it only needs the camera above the object; the wrist turns back on the way to "above") |
| above, down, lift (or look after its turns) | the other wrist turn of the same grasp (the jaws are symmetric; the grasp planner gives it as `rz_alt` when the camera stays clear there) |
| to bin, lower, up, home | the object turned 180° at the bin (flat, diagonal or dropped, either way fits; for "home" the wrist then ends nearer the home pose's turn); also when a check (the work-cell box) fails there; still refused: the other wrist turn for the whole pick, and the bin turn again |
| tilt, untilt | the hanging end's direction: 0, ±30, ±60° from the robot's |

Checked 2026-12-14 against the controller, for every graspable object in the
scene, starting from home and from straight above each object (where a side
view is needed), also with each grasp's other wrist turn to push toward the
joint limits: every side view found a reachable direction; a failing "home"
move was fixed by the 180° bin turn. One banana stayed not pickable: its grasp
with the camera away from its body needs a half wrist turn from home that the
IK refuses, and with the other turn it cannot be tipped in body-down.

## Checks

Every step has to pass:

- **Work cell** (`config/workcell.json`): flange inside the box
  x -750..-50, y -560..600, z 120..600 mm (widened on 2026-12-14, with the
  operator's approval, to cover the bins; y up to 600 since 2026-12-17, when
  the bins moved to the other side of the table). The fingertips stay at least
  5 mm above the table, and no step is faster than 30 %.
- **Heights**: every sideways move at travel or carry height (see above).
- **Bins**: the object's bin is taught and the bin wall height is set.
- **IK, with the controller** (read-only calls). Every MoveL is sampled
  every 20 mm or 5°. Each sample needs a solution next to the previous one
  (`GetInverseKinRef`), at least 3° inside the joint soft limits. No joint
  may jump more than 15° between samples (that would be a wrist flip), and
  |J5| must be at least 5° (wrist singularity). The last sample's joints
  (full precision) go into the MoveL.
- **Frames**: at start, forward kinematics of the current joints must give
  the flange pose the state stream reports, within 1 mm. Otherwise the IK
  check is switched off, and so is any tool with a non-zero offset (the IK
  must be the flange's).

Read from the controller: joint soft limits J1 ±175°, J2 -265..85°,
J3 ±160°, J4 -265..85°, J5 ±175°, J6 ±175°. Forward kinematics of the
current joints matched the reported flange pose to 0.002 mm. Tool 0/1 and
work object 0/1 have zero offsets, and the controller's TCP pose equals the
flange pose; the work-object offset in the state stream
(100, 200, 300, 10°, 20°, 30°) is not real.

## The work cell

Taught 2026-12-14 with `scripts/teach_pose.py` (the operator jogs the arm,
flange pointing down; the script only reads):

| pose | flange x, y, z (mm) | rz | fingertips above the table |
|---|---|---|---|
| home | -309.8, -92.8, 358.8 | 44.6° | 236 mm |
| bin A (cups) | -87.4, -509.9, 306.6 | 115.3° | 184 mm |
| bin B (banana) | -215.1, -513.5, 319.5 | 103.1° | 197 mm |
| bin C (cases) | -329.4, -497.8, 311.2 | 93.1° | 188 mm |
| bin D (ruler) | -433.1, -498.5, 322.1 | 86.7° | 199 mm |

```bash
python3 scripts/teach_pose.py bin_A --date 2026-12-14
python3 scripts/teach_pose.py --show home
```

Taught again on 2026-12-17, after the robot base and the table were moved
(the poses now: `config/workcell.json`). Since then `teach_pose.py`:

- refuses to save while a work object with an offset is active (the
  controller reports poses in its frame);
- stores a bin pose straight down above the fingertips, so a few degrees of
  tilt while jogging do not matter (up to 15°).

The board has no clock sync (its clock says 2000), so the date is given by
hand.

## The gripper

The Jodell gripper is driven by the controller, as gripper number 3
(`GetGripperConfig`; the same number as in the first gripper test). The
state stream now carries its position, done flag, fault and active bits
(`/fr5/state` "gripper").

- **0 % = open (40 mm), 100 % = closed**, as on a Robotiq gripper. This was
  first read the wrong way round (see the log below).
- Done flag after a move: 3 = at the position with nothing between the
  fingers, 2 = stopped on an object while closing.
- Right after a command the position reads 0 % for a moment.
- While idle the fault flag sometimes flickers to 1 (RS485 timeout) for a
  few seconds.
- `MoveGripper` must get `rotNum` as a double: the controller rejects an
  int.

## Sorting the table (the demo)

One command on the laptop, with the arm switched on, enabled, in automatic
mode, without error, the gripper active, and the operator at the emergency
stop:

```bash
scripts/sort_demo.sh                          # all five classes
CLASSES=cup,rpi_case,rdkx5_case,ruler scripts/sort_demo.sh
GLOBAL_PCT=20 scripts/sort_demo.sh            # the global speed set on the pendant
```

It restores the board's route to the controller, starts the board pipeline if
it is not running, opens RViz on the laptop (`viz/run_viz.sh`), and runs
`pick_run.py --loop` on the board in the terminal. The controller's address
is read from `~/.config/dreamkeeper/fr5.env` on the laptop (`FR5_IP`,
`FR5_LOCAL_IP`), not from this repo.

The loop checks readiness, lists what it sees (each object of the classes:
pickable, or why not), and waits for "go" typed in the terminal. Then, one
object after another, looking from home first and then from the other taught
views (`teach_pose.py view_2`, e.g. over the strip of table at the edge of the
home view) until one shows something pickable:

1. after the view settled (3.5 s at rest: stable objects, measured heights),
   the next pickable object (the sorter's choice first)
2. the bridge locked on it; its plan from home has to pass every check and
   the IK (else the object is skipped)
3. the pick and place as above, ending at home

Recoverable failures do not end the loop: a missed grasp (fingers fully
closed), an object dropping out while carried (the watchdog stops the arm),
a plan that does not pass, or one rejected after the closer look. The arm
goes back home (straight up if low, upright if tipped, the wrist turned in
place whichever way the IK accepts), looks again and tries again: up to 3
times per object, then the object is set aside; when nothing else is left,
the set-aside objects get one more round (things may have moved); 15
failures in one run stop it. Safety stops end the loop with the arm standing
where it is: controller error or collision, e-stop, safety stop, stale arm
state, the watchdog's speed, path or table limits, a gripper fault, a move
the controller refuses. Ctrl+C stops the arm.

The loop is plain Python, not an explicit state machine: each pick is the
planner's list of steps, run in order; failures are exceptions sorted into
recoverable (retry from home) and safety stops. The loop ends when, twice 3 s apart, nothing pickable is left; it
then lists what was sorted, what was skipped and why, and what is still on
the table and why it is not pickable (for example "at image border": move it
into view and run again).

## Running a pick

```bash
FR5_IP=<ip> python3 scripts/pick_run.py --cls rdkx5_case               # show only
FR5_IP=<ip> python3 scripts/pick_run.py --cls rdkx5_case --move \
    --pause-after look,down,lift      # waits for ~/pick_go after those steps
FR5_IP=<ip> python3 scripts/pick_run.py --home [--move]                # to home only
FR5_IP=<ip> python3 scripts/pick_run.py --up 80 [--move]               # straight up only
```

**Before it moves**, every one of these must hold, or it refuses:
- automatic mode, enabled, no error, e-stop or safety stop
- arm at rest
- tool and work object with zero offsets
- gripper 3 active, no fault
- a bridge plan that passed every check and was made at this rest
- the plan is for the class asked for
- the plan's gripper values are open 0 % and close 100 %

**Each MoveL** is one blocking XML-RPC call (tool and work object the active
ones, no blending). While it runs, a watchdog reading `/fr5/state` calls
`StopMotion` over its own connection when any of these happen:
- an error, e-stop or safety stop
- the state is stale for 0.5 s
- the tool is 1.5x faster than planned (scaled by the global speed) plus
  10 mm/s
- the flange is 15 mm off the straight line
- the fingertips come within 3 mm of the table
- there is no progress for 4 s, or the move takes too long

After it, the flange must be within 2 mm of the target, at rest.

**Gripper steps** run only without a gripper fault. The script waits for the
done flag to show motion and then a final value:
- after "open" the fingers must read open
- "down" is refused unless they still do
- after "close", fingers that stopped short of closed (or done flag 2) mean
  holding; fully closed means missed, and the script opens, goes back up
  and stops

**At "replan"** it waits for the bridge's new plan from this rest, for the
locked object, and goes on with that plan.

**Any stop** calls StopMotion and leaves the gripper as it is, so a held
object is not dropped.

## Log, 2026-12-14

Global speed in automatic mode 10 %, then 5 %. Operator at the e-stop;
every motion was started only after the operator's go.

1. **Bin D to home** (one MoveL, 426 mm). Stopped halfway by the script's
   own time limit, which assumed global speed 100 %; the arm stood on the
   straight line, no error. The time limit now uses the global speed, and
   the rest of the move arrived exactly at home (203 mm, 22 s, peak 11 mm/s).
2. **First pick, RDK X5 case.**
   - The look move went fine (169 mm, 20 s); the grasp moved 2.8 mm with
     the closer view.
   - The first gripper call was rejected (`rotNum` sent as an int). No
     motion; the script now treats any unexpected error as a stop.
   - On resuming, "open" sent 100 %, which on this gripper is closed: the
     scale had been read the wrong way round. The fingers stayed closed, the
     script took a 0 % reading right after the command as "open", and the
     arm went down onto the case. The move completed without an error. The
     operator saw it; the run was ended, and the arm was moved straight up
     80 mm. The case had been pushed 78 mm and turned about 105°, still
     standing.
   - Fixes:
     - the scale is now open 0 % / close 100 %, in `config/workcell.json`
       and checked by `pick_run.py`
     - the gripper wait no longer trusts the first reading
     - "open" must read open
     - "down" is refused unless the gripper reads open
3. **Second pick, the same case from its new place** (fresh look, plan and
   checks), with pauses after look, down and lift:

| step | result |
|---|---|
| look | 185 mm in 22.9 s, peak 10 mm/s |
| replan | grasp 1.5 mm from the plan made at the start position |
| open | 0 % (open), done flag 3, 1.8 s |
| above | 160 mm in 18.1 s |
| down | 80 mm in 32.6 s, peak 3 mm/s |
| close | stopped at 44 % with done flag 2 (holding): 22.4 mm between the fingers, the case is 20.7-22 mm |
| lift | 190 mm in 39.1 s |
| to bin | 486 mm in 50.7 s to bin C |
| lower, release, up | 52 mm down, open to 1 % (done flag 3), 52 mm up |
| home | 405 mm in 42.7 s |

About 4 minutes of motion at global speed 5 %, no error. The case went into
bin C.

4. **Raspberry Pi case into bin C**, the whole pick without pauses:
   - look 192 mm in 21.3 s; the grasp moved 2.9 mm with the closer view
   - open 0 % in 0.8 s; above 164 mm; down 80 mm in 32.6 s
   - close stopped at 51 % with done flag 2 (holding): 19.6 mm between the
     fingers. The case is 25 mm on its narrow side, so the fingers press it
     about 5 mm in at 50 % force; it held.
   - lift 190 mm; to bin 559 mm in 58 s; lower 45 mm
   - release: the script read 11 % with done flag 3 and stopped ("did not
     open"). A second later the gripper read 0 %: the position reading
     trails the done flag. Opening now waits for the reading to reach open
     (within the gripper's time limit). The last two steps (up 45 mm, home)
     were then run as single moves. The case was in bin C.

5. **Dark mug into bin A** (rim grasp: one finger inside the mug, one
   outside the wall, 20 mm below the rim, at least 60° from the handle),
   the whole pick without pauses:
   - look 109 mm; the grasp moved 4.0 mm with the closer view
   - open 0 % in 0.7 s; above 164 mm; down 80 mm in 32.6 s
   - close stopped at 94 % with done flag 2 (holding) on the mug's wall
   - lift 190 mm; to bin A 555 mm in 57.6 s; lower 56 mm
   - release 0 % in 2.0 s; up; home 473 mm in 49.4 s; no error

   Run with `--global-pct 15` (the operator's setting); the moves ran at
   the same speed as before (20 % moves at 9-12 mm/s).

6. **Folded ruler into bin D** (moved by the operator from the image border
   into view; standing on its 20 mm side, 244 mm long), the whole pick
   without pauses:
   - look 129 mm; the grasp moved 2.1 mm with the closer view
   - open 0 % in 0.8 s; above; down 93 mm in 37.8 s to 17 mm above the
     table
   - close stopped at 50 % with done flag 2 (holding): 20 mm between the
     fingers, the ruler's side
   - lift 190 mm; to bin D 469 mm in 49 s; release 0 %; home 425 mm; no
     error

7. **Ruler, tipped into bin D** (new placement for the 120 mm bins), with
   pauses after look, to bin and the last tilt step:
   - the look pose moved the camera only 47 mm from its home position (the
     ruler was already almost under it), too little for the two-view height
     measurement; the class height (34 mm) was used. A side view now comes
     first when the two views would be less than 80 mm apart.
   - open, down, close at 50 % (holding), lift to 311 mm, to bin D: as
     planned
   - the 9 tilt steps (10° each, 6.6 s each, fingertips held) ended exactly
     at the planned pose, the ruler hanging vertically, still held
   - "lower" (121 mm down with the gripper horizontal): after 103 mm the
     arm's wrist links, which hang below the flange when the gripper is
     horizontal, touched the table and the objects beside the bin. The
     planner checks fingers, gripper body, camera and the carried object,
     not the arm's links. The controller stopped it (collision, error
     [5, 1]; MoveL returned 186). The operator cleared the error, jogged
     the arm up by hand and released the ruler.
   - Fix: a tipped object is let go at the tilt height (its end 40 mm above
     the walls, about 190 mm above the bin floor), with no lowering.

8. **Dark mug by its handle into bin A** (new handle grasp, two-view height,
   object centred over the bin), pause after look:
   - height measured from home and the look pose (cameras about 100 mm
     apart): 75.0 mm (agreement 0.88); the mug is 70 mm. The other dark mug
     in view: 80.5 mm (0.82). The plan from the look pose had been made a
     moment before the measurement and used the class height (70 mm); the
     bridge now waits up to 3 s at a new rest for the measured height.
   - the handle grasp: jaws across the handle's outer bar, fingertips 45 mm
     above the table; the grasp moved 5.5 mm with the closer view
   - close stopped at 55 % with done flag 2 (holding): about 18 mm, the
     handle's thickness
   - before this run the plan was fixed to centre the object, not the
     fingertips, over the bin: held by the handle the mug hangs about
     50 mm to the side, and its far side would have reached past the
     120 mm bin's wall. The fingertips went 47 mm off bin A's centre.
   - lift, to bin A, lower 111 mm, release (open, done flag 3), up, home:
     no error

9. **Banana by its stalk** (193 mm long as measured from home), pause
   planned over bin B:
   - the grasp moved 6.8 mm with the closer view; open, down to 15 mm above
     the table, close stopped at 76 % with done flag 2 (holding), force 30 %
   - during the lift the banana slipped out of the fingers: held only at the
     stalk end, the body hangs off it as a lever. The operator called stop;
     StopMotion, the arm stood still above the grasp point.
   - the watchdog did not watch the gripper during moves: it now stops the
     arm when, with an object carried, the fingers close fully or the
     gripper reports the object dropped (fault 3).
   - retry at 80 % force (operator's choice): close stopped at 79 % (about
     8 mm, the stalk) with done flag 2; partway up the lift the fingers
     closed fully and the new check stopped the arm at once. A banana held
     only by its stalk end does not stay in this parallel gripper: the
     19 cm body is a lever on an 8 mm stalk and twists it out of the flat
     finger pads.
   - third try, at the operator's suggestion: the stalk's free end (6.5 mm
     from its tip) and 1 mm lower (fingertips 14 mm above the table), 80 %
     force. Close stopped at 82 % (holding); the banana stayed in through
     the 370 mm lift and the move over bin B. Over the bin the fingers crept
     to 96 % (the stalk end being squeezed thin). On the first tilt step
     they reached 97 % and the drop check stopped the arm. The operator
     took the banana out by hand; the arm went home (one checked move).
     A new `--tilt-release MM` mode (tip, lower MM, open, back up, tip back,
     home) was ready but not used to the end.
   - Result: with flat pads, a banana held by its stalk gets off the table
     and over the bin, but not reliably into it. Not used in the demo.

10. **Sorting loop, 2026-12-14** (`pick_run.py --loop`):
    - first run at global speed 5 %: too slow (about 4 minutes a pick); stopped
      by the operator while carrying the RDK X5 case. Step speeds raised to
      travel 30, lift / bin / approach 20, down 10 %. `--place-held` finished
      that placement.
    - the speed figures were off by 2: 100 % MoveL at global 100 % is about
      1000 mm/s on this FR5 (not 480): 20 % moves at global 5 % peaked at
      10-12 mm/s, a 30 % move at global 50 % reached 125 mm/s and the
      watchdog (limit computed with 480) stopped it. Fixed in `pick_run.py`.
      Global speed set to 25 %: travel about 75 mm/s, down about 25 mm/s.
    - at 25 %: ruler to D (tipped, released at the tilt height) 56 s, Pi case
      to C 37 s; a mug held by its handle would have put the fingertips 16 mm
      outside the work-cell box over bin A (now: the object turned 180° at
      the bin); then banana to B (75 s), Pi case to C, Pi case to C (45 s
      each), 170 s for three. Skipped: a banana that could not be tipped, a
      mug whose bin move had no IK solution (now: the other wrist turn).
    - the banana is now dropped, not tipped (operator): centred over bin B,
      turned onto its diagonal, straight down 50 mm, open.
    - next run: Pi case to C (69 s); the banana's stalk end was missed twice
      (fingers closed past it), then skipped; a mug 33 cm from the robot base
      had no IK solution for coming down on its handle. The way home after a
      miss needed a 170° wrist turn the wrist joint could not do the short
      way: the move home now turns the wrist in place first, whichever way
      round the IK accepts (here -190°: J6 from -137° to +53°).
    - the banana is now gripped in the middle of its stalk (operator), not at
      its free end.

**Speed readings:** the state stream's global speed for automatic mode read
0.10 and later 0.05, but the moves ran at the same speed both times (20 %
moves at 9-12 mm/s, about 10 % of full speed). The script's speed limit
uses the reported value, so it errs on the low side (it would stop a move,
not let one run fast).

## Dry run before the first motion

The six grasps the sorter planned live on 2026-12-11 went through steps,
checks and the controller's IK, from home with the taught bins and the
150 mm walls: all pass; |J5| 90°, at least 7° from the joint limits, no
joint step over 8.3° between samples; the banana is carried at 379 mm
(fingertips), the others at 201 to 234 mm.

Tests: `python3 scripts/pick_plan.py` covers:
- the look pose on the camera axis and the rise from a low start
- travel and carry heights, and lifting over the bin walls
- an untaught bin, an unknown wall height and a bin outside the box
- a too-fast step and a sideways move too low
- the gripper values

## Not done yet

- The banana: needs softer or shaped finger pads for the stalk grip.
- The ruler's tipped release at the tilt height (the tilt itself worked).
- A pick at a higher global speed for the video.
- An arm-link clearance check (wrist links against the table and objects)
  for tipped poses.
- A sorting loop: pick_run handles one object; the next object needs a new
  run from home.
