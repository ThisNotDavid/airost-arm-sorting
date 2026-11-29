# Real arm from ROS 2

The real arm can repeat the Gazebo sort. `sort_cubes.py` runs in the sim as usual, and `real_arm.py` sends the sim's joint angles to the real arm over the BlueBee 20 times a second. The colour decisions come from the sim's camera, and the real arm copies the motion with real cubes placed where the sim's cubes are.

Steps 0 to 5 also set up the link for the README's hardware demos, [Real arm in Gazebo and RViz](../README.md#real-arm-in-gazebo-and-rviz) and [RViz drives the arm](../README.md#rviz-drives-the-arm).

Each update is one text line of six servo angles in tenths of a degree, servos 0 to 5 (base, shoulder, elbow, wrist roll, wrist pitch, gripper), for example `900 900 450 900 900 0`. The arm ignores any line that isn't exactly six numbers from 0 to 1800. It moves each servo towards the last line at up to 100°/s, starting from the angles it was outputting, so a big jump, a typo or a resumed link can't slam it. After the first good line it ignores the remote until reset. If the link drops, it finishes the move and holds.

Positions below are in mm from the waist axis. x is where the arm faces with the base servo at 90°, y is to the arm's left. "Left" is as seen standing behind the arm, facing where it faces.

## 0. Kit and safety

- **Tools:** calipers, a phone inclinometer app (or a small spirit level and set square), masking tape, a pencil, a logic analyser or scope for fault-finding, and a current readout on the servo supply (bench supply or USB meter) if you have one.
- **Cubes:** red, green and blue, 40 mm wide. The jaws can't grip 20 mm. Height 25–40 mm is fine, because only the width matters to the jaws. The sim keeps its 25 mm cubes.
- **Bins:** open boxes 70–85 mm across with walls 30 mm or lower. The real cube is gripped 12.5 mm above its bottom like the sim's, so its bottom follows the path MoveIt planned to clear the sim's 30 mm walls.
- **Emergency stop:** the servo power switch or plug. Keep a hand on it for every first move. The Blue Pill's reset is not an emergency stop: `Servo_Init()` snaps every servo to its start angle.
- Clear 30 cm around the arm.

## 1. Flash the firmware

1. In your CubeIDE `roboticArm` project (see [Setting up a project](../firmware/README.md#setting-up-a-project-in-stm32cubeide-211)), copy `link.c`, `main.c` and `servo.c` from `firmware/arm/` into `Core/Src`, and `link.h` and `servo.h` into `Core/Inc`. The `.ioc` hasn't changed, so there's nothing to regenerate.
2. Select the project and press F5 (Refresh) so CubeIDE sees `link.c`.
3. Build: 0 errors, 0 warnings.
4. Flash: **Run → Run As → STM32 C/C++ Application**.
5. Check the remote still drives the arm. Serial control only starts with the first line.

## 2. Pair and bind the BlueBee

On the laptop, run `bluetoothctl`, then inside it:

```text
power on
agent on
default-agent
scan on
```

Wait for the module to appear (named HC-05, HC-06, linvor or similar). To be sure which one it is, switch the arm off and on and watch which device disappears. Note its MAC, then:

```text
scan off
pair <MAC>
trust <MAC>
quit
```

The PIN is usually 1234, otherwise 0000. Then:

```bash
sudo rfcomm bind 0 <MAC> 1
ls -l /dev/rfcomm0               # crw-rw---- root dialout, so your user must be in dialout
stty -F /dev/rfcomm0 raw -echo   # stops the tty echoing the arm's messages back to it
```

The bind doesn't survive a reboot. Run `rfcomm bind` and `stty` again after each boot. `sudo rfcomm release 0` removes it.

## 3. Open the link (terminal A)

```bash
cat /dev/rfcomm0
```

Leave it running. It holds the Bluetooth connection open, so every later write reuses it instead of reconnecting, and it shows the arm's messages. Press the Blue Pill's reset: `Getting ready...` appears, then 5 s later `Done. Remote control enabled.` That proves the pairing, the baud rate and the arm-to-laptop direction. After that the arm reports its servo angles 20 times a second (`S 900 900 450 900 900 0`, see [the README](../README.md#real-arm-in-gazebo-and-rviz)) until the first line from the laptop. If the arm's power is cycled, the BlueBee loses power and `cat` ends, so start it again.

## 4. Helpers (terminal B)

From the repo root, with the container running (`./docker/run.sh` in another terminal), paste:

```bash
line() {
  printf '%s\n' "$*" > /dev/rfcomm0
}
at() {
  docker/exec.sh python3 -B src/fabri_arm_description/scripts/real_arm.py "$@"
}
```

- `line 900 900 450 900 900 0` sends one line. A typo can't slam the arm, but it still goes to the wrong place, so read each line before pressing Enter.
- `at X Y Z` prints the line that puts the gripper's TCP at (X, Y, Z) with the jaws open and the trims applied. `at X Y Z closed` closes the jaws. Use them together: `line $(at 128 23 80)`.

## 5. Take over and check directions

After a reset the remote mode holds the arm at `0 900 450 900 0 0`: base turned to its right-hand end, gripper at right angles to the arm. That's the firmware IK at (0, 0, 24), where `atan2(0, 0)` gives base 0°.

1. `line 0 900 450 900 0 0` changes nothing, but from now on the remote is ignored until reset.
2. `line 900 900 450 900 900 0` moves to the sim's home: base forward, arm straight up, gripper in line with it.
3. From home, send each line below, watch, then send home again:

| Line | Joint | Expected |
|---|---|---|
| `line 950 900 450 900 900 0` | base | turns to the arm's left (anticlockwise seen from above) |
| `line 900 950 450 900 900 0` | shoulder | upper arm leans back |
| `line 900 900 500 900 900 0` | elbow | forearm leans forward |
| `line 900 900 450 900 950 0` | wrist pitch | gripper tilts back |
| `line 900 900 450 950 900 0` | wrist roll | note which way (the sort keeps it at 90°) |
| `line 900 900 450 900 900 100` | gripper | note whether it opens or closes |

Forward is where the arm reaches when you push the remote's left stick up. If any of the first four goes the other way, stop. The sim and the arm disagree on that joint, and the fix is a sign in `servo_line()`, not a trim.

## 6. Gripper

1. At home, step the last number from 0 towards 1800 in steps of 50 (5°). At each step, measure the gap between the jaw tips with calipers.
2. Write the table down (angle, gap) and keep it in `docs/`. It's what the sim gripper will be refitted to later.
3. When the gap stops changing or the servo buzzes, the jaws are at a stop. Go back 5° and no further on that side.
4. `GRIP_OPEN` is the angle with a gap of at least 50 mm, or the widest before the stop.
5. `GRIP_CLOSED`: hold a 40 mm cube centred between the jaws and close 2° (20) at a time until it holds against a gentle tug, then one step more. Then check three things:
   - The servo doesn't buzz continuously.
   - The current while holding is under half the gripper servo's stall current from its datasheet.
   - With no cube at all, the jaws at `GRIP_CLOSED` aren't against their stop. The sim starts with its jaws closed, so an empty gripper must not stall at this angle.
6. Put both angles, in degrees, at the top of `src/fabri_arm_description/scripts/real_arm.py`.

## 7. Trims

Servo angles step in 1.8° (20 in a line), so step one tick at a time and look for the tick nearest true. You never need to work out a sign:

1. **Shoulder:** inclinometer on the upper arm's flat side. Step the second number until the upper arm is vertical. Trim = (value − 900) / 10.
2. **Elbow:** shoulder at its new value. Step the third number until the forearm is vertical. Trim = (value − 450) / 10.
3. **Wrist pitch:** step the fifth number until the gripper body is vertical. Trim = (value − 900) / 10.
4. **Wrist roll:** step the fourth number until the jaws close left and right, across the arm's reach. Trim = (value − 900) / 10.
5. Leave the base at 0, because step 8 lays the table out around wherever the arm actually points.
6. Put the trims, in degrees, in `TRIM` in `real_arm.py`. `at` and the bridge run from the source file, so they apply at once.

## 8. Place the cubes with the arm

Each cube goes exactly where the arm will grip it, which cancels the remaining calibration and the 1.8° steps. For each cube:

| Cube | X | Y |
|---|---|---|
| blue | 128 | 23 |
| red | 196 | 42 |
| green | 131 | 92 |

1. `line $(at 128 23 80)`, then `line $(at 128 23 12.5)`. Watch the jaw tips on the way down. If they're about to touch the table, send the 80 mm line again, and shim the arm's base up by the shortfall plus 3 mm (board or card under the base). The cubes and bins stay on the table, because the sim's grip height is fixed at 12.5 mm.
2. Slide the cube between the open jaws, centred, with a face towards the waist axis. The jaw faces should be parallel to the cube's faces, or redo the roll trim. If the cube is too tall for the gripper's palm, use a shorter 40 mm block.
3. Tape round the cube's footprint.
4. Grip and lift: `line $(at 128 23 12.5 closed)`, then `line $(at 128 23 80 closed)`. The cube should come up square and stay put.

## 9. Place the bins by dropping

With a cube held (step 8.4), move over the bin and let go, for example for blue:

```bash
line $(at 190.3 -88.8 80 closed)
line $(at 190.3 -88.8 80)
```

| Bin | X | Y |
|---|---|---|
| red | 54.4 | −202.8 |
| green | 135.0 | −160.9 |
| blue | 190.3 | −88.8 |

Drop three times per bin and centre the bin on where the cube lands. Neighbouring bin centres are 91 mm apart, so bins wider than 85 mm touch. Between two lines every joint moves at once, so the path isn't a straight line in space. Keep it clear.

## 10. Dry run, then the real run

```bash
ros2 launch fabri_arm_description sim.launch.py world:=sort                          # container shell 1
ros2 launch fabri_arm_moveit_config move_group.launch.py                             # container shell 2
docker/exec.sh python3 -B src/fabri_arm_description/scripts/real_arm.py > /dev/rfcomm0  # terminal B
ros2 run fabri_arm_description sort_cubes.py                                         # container shell 3
```

When the bridge starts, the arm moves to the sim's pose (home, jaws at `GRIP_CLOSED`). Do the first run with no real cubes and watch every move: the jaw tips clear the table, the swings clear the bin walls, and the arm doesn't fall behind the sim. Then restart the sim (its sorted cubes stay in their bins), put the real cubes on their tape and run again.

## 11. Record a fallback

The sim's lift fails about one run in ten, and the real arm repeats any retry. Before starting `sort_cubes.py`, record from another container shell with `ros2 bag record -o ~/ws/log/demo_run /joint_states`, and stop it with Ctrl-C after the sort (`log/` is git-ignored). To replay a clean run, stop the sim and `move_group` so nothing else publishes `/joint_states`, start the bridge, then `ros2 bag play ~/ws/log/demo_run`.

## 12. Demo day

1. Power the arm. Run `rfcomm bind`, `stty`, then `cat` in terminal A. Reset the arm and check the boot text.
2. Cubes on their tape, bins in place.
3. Start the sim and `move_group`, then the bridge.
4. Run the sorter, or play the bag.
5. Afterwards: Ctrl-C the bridge (the arm holds), then reset the arm to hand it back to the remote.

## 13. Fault finding

| Symptom | Measure | Cause and fix |
|---|---|---|
| No boot text in `cat` | `bluetoothctl info <MAC>` says `Connected: yes`. The module's LED blinks fast when not connected. | Not paired or bound, or wrong MAC. Redo step 2. |
| Boot text arrives, but lines don't move the arm | Logic analyser on PA10 and GND, UART decode at 9600 8N1. Each line should show in ASCII, idle high, 104 µs bits. | PA10 flat: the BlueBee's TX isn't wired to PA10 (the arm only ever sent before). Bytes present: debug in CubeIDE and watch `rx_head` (counts up), `link_on` (1 after the first line) and `link_servo` in Live Expressions. |
| `Getting ready...` in the middle of a run | Scope the servo supply at the board, triggered on a fall below 4.5 V. | Brown-out from servo current. Use a stiffer supply, 1000 µF across the servo rail, shorter and thicker leads. |
| Gripper buzzes while holding | Servo supply current | `GRIP_CLOSED` is past the squeeze. Back off 2°. |
| Cube slips in the jaws | Tug test at the grip | Close 2° more (watch the current), or put rubber bands on the jaws. |
| A jaw lands on a cube | Its tape outline from step 8 | The cube is off its tape, or `GRIP_OPEN` is too narrow. |
| Motion moves in small steps | Scope a servo signal: the pulse width changes in 20 µs steps. | Expected. The servo timers tick every 20 µs, which is 1.8°. |
| The bridge exits with `OSError` | | The Bluetooth link dropped, and the arm finishes its move and holds. Restart `cat` and the bridge. |

## Limits

- The arm runs open loop, with no feedback.
- The colour decisions come from the sim's camera.
- Servo angles step in 1.8°. The fix is TIM1 and TIM4 at prescaler 72−1 and period 20000−1 (1 µs ticks) with `pulse_us_to_ticks()` returning microseconds, regenerated in CubeMX.
- After the first line, the remote is ignored until reset.
