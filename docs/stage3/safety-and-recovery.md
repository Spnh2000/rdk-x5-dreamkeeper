# Safety, known issues and recovery

State: 2026-12-17. The robot is a Fairino FR5 collaborative arm with a
Jodell EPG40-050 gripper, run from the RDK X5 on its wrist. Commands below
run **on the board** (`ssh sunrise@<board-ip>`) unless noted.

## Before the arm moves

- Someone stands at the pendant's **emergency stop** whenever the arm is
  enabled. Nobody else within reach of the arm.
- Pendant: automatic mode, arm enabled, no error, **global speed 25 % or
  less**.
- Pendant: **tool 1 and work object 1** active (Initial → Base → TCP /
  Workpiece → select → **Apply**; selecting alone does not switch). Both
  have zero offsets; the software refuses to move or to teach with any other.
- The gripper is empty, and the bins are where they were taught
  (`python3 ~/dreamkeeper/scripts/teach_pose.py --show bin_A`, ...).
- Only the five known objects on the table. The camera sees nothing else as
  an obstacle (see [Known issues](#known-issues)).

## What protects what

| Layer | What it does | Where |
|-------|--------------|-------|
| Emergency stop | the operator's button on the pendant: the controller stops the arm; the runner sees the e-stop in the arm state and ends the run | FR5 controller |
| Voice "stop" | stops the arm within the current move (`StopMotion`), acting on the partial result, before the word ends; the gripper keeps what it holds. "start" carries on only if the arm was not moved (≤ 5 mm) and has no error, else the run halts | `ros/voice_node.py`, `scripts/pick_run.py` |
| Speed | refuses to start above the global speed it was given (`--max-global-pct 25`); each move at most 30 % of the global speed, into the grasp at 10 %; tool speed capped at 350 mm/s and joints at 20°/s at any global speed | `scripts/pick_run.py` |
| Work cell | every step's flange pose inside the box x −750..−50, y −560..600, z 120..600 mm (base frame); fingertips at least 5 mm above the table; sideways moves only at travel height, above the bin walls and the tallest object (seen or not) | `ros/fr5_bridge_node.py`, `config/workcell.json` |
| IK, with the controller | every move sampled every 20 mm or 5°: a solution next to the previous one, 3° inside the joint limits, no wrist flip (no joint jumps > 15°), away from the wrist singularity | `ros/fr5_bridge_node.py` |
| Watchdog during each move | `StopMotion` over its own connection when: an error, e-stop or safety stop is reported; the arm state is 0.5 s old; the tool is 1.5x faster than planned + 10 mm/s; the flange is 15 mm off the straight line; the fingertips come within 3 mm of the table; no progress for 4 s. After each move the flange must be within 2 mm of the target | `scripts/pick_run.py` |
| Gripper | closes only without a gripper fault; fully closed = missed (opens, goes up, tries again); while carrying, the arm stops if the fingers close fully or the gripper reports a drop. Close force per class (cases 15 %, cup 30 %, banana 80 %) | `scripts/pick_run.py`, `config/workcell.json` |
| Frames | at start, forward kinematics of the joints must match the reported flange pose within 1 mm; tool and work object must have zero offsets | `ros/fr5_bridge_node.py`, `scripts/teach_pose.py` |
| Warnings | a beep before every arm move; spoken "Starting. Please stand clear of the arm.", "Paused.", "Halted. Please check the arm.", "Emergency button pressed.", "Arm error." (urgent ones cut in) | `ros/speaker_node.py`, `config/speech.json` |
| Hands off the controller | the software never changes the mode, enables the arm, clears an error or changes a setting. Only the operator does, on the pendant | all |

Any stop leaves the arm standing and the gripper as it is, so a held
object is not dropped. Details of the checks: [arm-bridge.md](arm-bridge.md).

## Safe shutdown

1. Say **"stop"** (or press the emergency stop) and wait until the arm stands.
2. If the gripper holds something: [recovery](#recovery) below.
3. Stop the software on the board:

   ```bash
   sudo systemctl stop dreamkeeper; ~/dreamkeeper/scripts/stop_sorter.sh
   ```

   From the laptop in one line:
   `ssh -t sunrise@<board-ip> 'sudo systemctl stop dreamkeeper; ~/dreamkeeper/scripts/stop_sorter.sh'`
4. Disable the arm on the pendant.
5. Board off: `sudo systemctl stop cam-service; sync; sudo poweroff`.

`sudo systemctl disable dreamkeeper` keeps it from starting at the next
power-on.

## Recovery

| Situation | What to do |
|-----------|------------|
| "Halted. Please check the arm." / the runner stopped | read why: `tail -30 ~/voice_run.log` (the line `STOPPED: ...`). Clear any error on the pendant. Then restart (below) |
| Arm error or emergency stop | release the e-stop, clear the error on the pendant, enable the arm, then restart (below). The runner never clears errors itself |
| The arm stopped while carrying a cup or a case, pointing down | `pick_run.py --place-held <class> --move` puts it into its bin, then goes home |
| The arm stopped holding the banana or the ruler | these two go into their bins tipped, which has no tested recovery command: hold the object, open the gripper on the pendant, then `pick_run.py --home --move` |
| The arm stopped low, near an object | `pick_run.py --up 80 --move`, then `pick_run.py --home --move` |
| The arm stopped tipped, or `--home` refuses | the operator jogs it clear on the pendant, pointing down, then `pick_run.py --home --move` |
| "the gripper is holding something: take it out first" | take the object out by hand with the arm disabled, or open the gripper on the pendant; then say "start" |
| "The arm is not ready." | the pendant: automatic mode, enabled, no error, tool 1 / work object 1, global speed ≤ 25 % |
| Nothing happens on "start" | the speaker says "Sorter ready." when the runner listens. Check the microphone: `python3 ~/dreamkeeper/ros/voice_node.py --test` (with the service stopped) |
| RViz on the laptop is empty | after the laptop's cable connection was reset: close RViz and start `viz/run_viz.sh` again (laptop) |
| No speech | [speaker.md](speaker.md#troubleshooting); the robot works without it |

Each `pick_run.py` command in the table also takes `--global-pct 25
--max-global-pct 25` (the pendant's global speed; without them it refuses
above 10 %). They need the pipeline (arm state, bridge),
and the service's own runner must not act at the same time. So pause the
service's loop and end its voice runner, which only waits for a command
after a halt:

```bash
MAIN=$(systemctl show -p MainPID --value dreamkeeper)
sudo kill -STOP $MAIN                                    # pause the service's loop
pkill -INT -f '^python3 [^ ]*/pick_run\.py --voice'      # end its voice runner
source /opt/tros/humble/setup.bash
set -a; source ~/.config/dreamkeeper/fr5.env; set +a
cd ~/dreamkeeper/scripts
python3 pick_run.py --home --global-pct 25 --max-global-pct 25            # show only
python3 pick_run.py --home --move --global-pct 25 --max-global-pct 25     # moves
sudo kill -CONT $MAIN            # the loop starts a new voice runner within 5 s
```

Without `--move` each command only prints what it would do. Every one goes
through the same checks and watchdog as a pick.

**Restart** (always these three, in this order):

```bash
sudo systemctl stop dreamkeeper; ~/dreamkeeper/scripts/stop_sorter.sh; sudo systemctl start dreamkeeper
```

The gripper is activated again at start (the fingers open and close once),
and the speaker says "Sorter ready." when it listens.

## Known issues

| Issue | Effect | Workaround |
|-------|--------|------------|
| The camera only knows the five classes | anything else on the table (a phone, a hand) is not seen and is not an obstacle; moves stay above the tallest known object (95 mm) | keep the table clear of other things; the operator at the e-stop |
| No new plan from straight above | the most common failure (7 of 10 in the logged runs): an object at the edge of the home view is detected weakly from the closer view | the robot goes home and tries again, up to 3 times per object, then leaves it for a last round |
| The home view also sees bins B, C and D | objects lying in a bin are recognised by position and left there (taught bin + 30 mm); an object on the table within 30 mm of a bin wall is also left | keep objects away from the bins |
| Table edges | home and the second view cover about 95 % of the table; objects outside both views or outside the work-cell box are reported as not pickable | move them inward |
| `systemctl stop dreamkeeper` takes longer than its 20 s limit | `systemctl status` shows "failed (timeout)" after a stop | harmless: `stop_sorter.sh` removes what is left; start again with the three-line restart |
| Controller error [1, 32] when carrying on after a pause | the run halts (seen once) | clear the error on the pendant, recover the arm (above), restart |
| Slow | 58 s per object (median): the speed limits are set for safety, the vision takes well under a second | none planned |
| Tool or work object not 1 | the controller reports poses in the active work object's frame: positions would be off by its offset | the software refuses; set tool 1 / work object 1 on the pendant |
| Board clock | the board has no internet and no clock sync: its clock says 2000-01-01, so log times are wrong | `teach_pose.py --date` takes the date by hand |
| Laptop cable reset | the laptop's temporary address on the board's network is lost, RViz goes empty | add the address again (`nmcli device modify <cable interface> +ipv4.addresses 192.168.127.100/24`), start `viz/run_viz.sh` again |
| Board ↔ controller route | the board reaches the controller by a temporary address and route, lost when the link drops | the boot script sets it again within 10 s (`scripts/arm_route.sh`) |
| Moving the base or the table | bins, home and views are taught in the base frame | teach them again ([arm-bridge.md](arm-bridge.md#the-work-cell)); the camera calibration stays valid (it is on the wrist) |
