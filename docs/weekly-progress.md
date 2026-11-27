# Weekly Progress

## Week 1 (27 Oct – 7 Nov 2026)

<table>
<tr>
<th align="left" width="28%">What progress have you achieved this past week?</th>
<td>

- Set up a ROS 2 Humble development environment in Docker. The image includes MoveIt 2, Gazebo 11, ros2_control and OpenCV.
- Enabled NVIDIA GPU passthrough to the container (RTX 4050). RViz renders on the GPU at about 30 fps.
- Ran the MoveIt Panda demo, and planned and executed moves to target poses in RViz.

</td>
</tr>
<tr>
<th align="left">Proof of progress (screenshots, links, photos)</th>
<td>

- [2862a58](https://github.com/ThisNotDavid/airost-arm-sorting/commit/2862a58): Docker-based ROS 2 Humble environment
- [931b70d](https://github.com/ThisNotDavid/airost-arm-sorting/commit/931b70d): host GPU group named in the container

The MoveIt Panda demo in RViz, running in the container:

![RViz with the MoveIt Panda demo and its MotionPlanning panel](images/week1-panda-moveit-rviz.png)

`glxinfo` inside the container: OpenGL renders on the RTX 4050.

![Terminal in the container showing the OpenGL renderer is the NVIDIA GeForce RTX 4050 Laptop GPU](images/week1-container-gpu.png)

The week's commits on GitHub:

![GitHub commit list for 6 Nov 2026](images/week1-commits.png)

</td>
</tr>
<tr>
<th align="left">What challenges/problems are you encountering?</th>
<td>

- **Solved:** ROS 2 has no packages for Ubuntu 26.10, my laptop's release at the time. Everything runs in a Docker container instead.
- **Open:** waiting for the mentor to confirm whether the arm can be exported from existing Fusion 360 CAD, or must be redone in SolidWorks with sw2urdf.

</td>
</tr>
<tr>
<th align="left">What have you learnt this past week?</th>
<td>

- Each ROS 2 release is built for one Ubuntu LTS release, so a container separates the ROS version from the host OS.
- How to pass an NVIDIA GPU into a container (`--gpus all`) and offload rendering to it on a hybrid-graphics laptop (`__NV_PRIME_RENDER_OFFLOAD`).
- How MoveIt plans and executes in RViz: pick a planning group, set a goal pose, plan, then execute the plan on the controllers.

</td>
</tr>
<tr>
<th align="left">What is the plan for next week?</th>
<td>

- Teleoperate the joints (RViz sliders, rqt) to understand the arm's degrees of freedom.
- Write a MoveIt script (Python or C++) to send the arm to given XYZ coordinates.
- Start the arm CAD and the test environment (3 colour bins, 3 coloured cubes) and export them to URDF.

</td>
</tr>
</table>

## Week 2 (8 – 15 Nov 2026)

<table>
<tr>
<th align="left" width="28%">What progress have you achieved this past week?</th>
<td>

- Hardened the Docker setup. ROS 2 traffic stays on the laptop, only my own user can open windows on the display, and `./docker/run.sh rebuild` replaces the running container. `tests/run_sh_test.sh` checks this without Docker.
- Rebuilt the image on Ubuntu 26.04 LTS and verified it end to end: GPU rendering, the Panda demo in RViz, a second terminal attaching to the same container, and a rebuild.
- Chose the arm: the open-source Cults3D design I built and programmed for the UTM Robotic Arm Workshop 2025 ([my-first-robotic-arm](https://github.com/ThisNotDavid/my-first-robotic-arm)). It has 5 rotary joints (base yaw, shoulder, elbow, wrist roll, wrist pitch) plus a gripper, with a 12 cm upper arm and forearm.
- Wrote `panda_move_to_xyz`, a MoveIt 2 node that moves the Panda's gripper to an XYZ target, pointing straight down. Added `docker/exec.sh` to run one command in the running container.
- Built the arm's ROS 2 package, `fabri_arm_description`. The URDF is generated from the Fusion 360 file: a script on Windows exports it, and `cad_to_home.py` converts that export. All joints at zero is the firmware's home pose, and every joint angle is the servo angle minus a fixed offset.
- Viewed the arm in RViz with a slider per joint (the brief's teleoperation step).
- Simulated the arm in Gazebo Classic with servo-like control: a PID per joint with torque capped at the MG996R and SG90 stall torque. The arm holds still, reaches its joint limits, holds the worst gravity load at 58 % of the shoulder servo's torque, hits the firmware's targets with the gripper pointing down, and picks up and holds a 25 mm cube.

</td>
</tr>
<tr>
<th align="left">Proof of progress (screenshots, links, photos)</th>
<td>

- [e1fce79](https://github.com/ThisNotDavid/airost-arm-sorting/commit/e1fce79): project brief and arm CAD instructions
- [b88d7a7](https://github.com/ThisNotDavid/airost-arm-sorting/commit/b88d7a7): hardened `run.sh` and its test
- [a43e70d](https://github.com/ThisNotDavid/airost-arm-sorting/commit/a43e70d): `fabri_arm_description`, the URDF from the CAD, RViz and the Gazebo sim
- [2ed2012](https://github.com/ThisNotDavid/airost-arm-sorting/commit/2ed2012): the gripper's 4-bar linkage
- [bc95310](https://github.com/ThisNotDavid/airost-arm-sorting/commit/bc95310): the Panda move-to-XYZ node and `exec.sh`
- Tests: `tests/run_sh_test.sh` and `test_firmware_fk.py` pass, and `sim_check.py` passes all 20 checks (on Gazebo Classic at the time).

The arm in RViz, posed with the Joint State Publisher's sliders, one per joint:

![RViz showing the arm with the Joint State Publisher slider window](images/week2-arm-rviz-sliders.png)

The arm in Gazebo Classic with the test cube:

![Gazebo Classic showing the arm with its gripper open beside a red cube](images/week2-arm-gazebo-cube.png)

</td>
</tr>
<tr>
<th align="left">What challenges/problems are you encountering?</th>
<td>

- **Solved:** week 1's blocker. The mentor approved exporting the URDF from Fusion 360 instead of SolidWorks + sw2urdf, and a 5-axis arm instead of 6-axis.
- **Solved:** the design's licence is Cults "Private use", so the CAD and the meshes stay out of this public repo (`cad/README.md` says where to get the CAD). Anyone cloning the repo gets the arm drawn and simulated with boxes and a cylinder.
- **Solved:** the export had swapped the wrist roll and pitch names, and the roll comes first in the chain.
- **Solved:** a held cube tilted in the gripper. The export's simplified collision shape filled the gaps between the base legs, and its welded fingers closed in a V. The gripper is now modelled as its real 4-bar linkage, rebuilt from the pin holes in the mesh, and the cube is held flat (under 1° of tilt).
- **Found:** the CAD shows two offsets the firmware ignores. The shoulder shaft is 13.9 mm in front of the base axis and the forearm is 122.3 mm long, so firmware targets land about 16 mm off on the CAD geometry.
- **Open:** to check with the mentor whether it is fine that the public repo shows the arm as simple shapes.

</td>
</tr>
<tr>
<th align="left">What have you learnt this past week?</th>
<td>

- How URDF and xacro describe a robot (link frames, joint axes, limits), and why the choice of zero pose matters: here it makes each joint angle the servo angle minus a fixed offset.
- Checking a model against known-good code: running the firmware's inverse kinematics through the URDF confirmed the joint chain and exposed the CAD's offsets.
- How ros2_control drives simulated joints: an effort PID per joint, with the torque capped, behaves like a hobby servo.
- URDF only describes trees, so a closed linkage like the 4-bar gripper needs a loop joint in the physics engine, and RViz needs fitted mimic joints.
- Collision geometry matters as much as visuals: a simplified hull silently changed how the cube sat.
- MoveIt can be driven through `move_group`'s `/move_action` action, the same interface RViz's MotionPlanning panel uses.

</td>
</tr>
<tr>
<th align="left">What is the plan for next week?</th>
<td>

- Set up MoveIt for this arm (`fabri_arm_moveit_config`). With 5 joints it can't reach every 6-D pose, so use position-only IK and top-down grasps.
- Send this arm to given XYZ coordinates through MoveIt, as `panda_move_to_xyz` does for the Panda.
- Build the test environment in Gazebo: 3 colour bins, 3 coloured cubes and a camera.
- On the real arm, check three things the sim assumes: which way the wrist roll servo turns, how the gripper servo angle maps to jaw opening, and that wrist pitch at 90° puts the gripper in line with the forearm.

</td>
</tr>
</table>

## Week 3 (16 – 22 Nov 2026)

<table>
<tr>
<th align="left" width="28%">What progress have you achieved this past week?</th>
<td>

- Moved the whole stack to the latest releases: ROS 2 Lyrical Luth (LTS to 2031, on Ubuntu 26.04, the same as my laptop), Gazebo Jetty and MoveIt 2.15. Ported the arm's simulation to Gazebo Jetty, using `sim_check.py` as the spec. All 20 checks pass, and the joints track more tightly than before (0.1° instead of up to 1°).
- Wrote an analytic IK on the real CAD geometry: the firmware's triangle plus the 13.9 mm shoulder offset, the 122.3 mm forearm and the TCP's 4.5 mm side offset. Every target lands within 1 mm with the gripper pointing down. The firmware's version was 16 mm off.
- Set up MoveIt for the arm (`fabri_arm_moveit_config`): planning groups, collision pairs from `collisions_updater`, limits and controllers.
- Built the test environment: a red, a green and a blue cube on a loading lane, three bins of matching colours, and an overhead camera.
- Wrote `sort_cubes.py`. OpenCV finds each cube and its colour, the colour picks the bin (there is no cube-to-bin mapping in the code), and MoveIt plans each move around the bins with the held cube attached to the gripper.
- Wrote `sort_check.py`, which shuffles the cubes into a random order, runs the sorter and checks with Gazebo's ground truth that every cube is in its own bin.
- Did the brief's optional extra: the bins are found from ArUco tags instead of fixed positions. Each bin has a tag beside it, whose ID gives the bin's colour and whose corners give its position. Two more tags at measured spots give the camera's pose, so the same code will work with a real webcam mounted anywhere above the table. That is the first step towards running the sort on the real arm.
- `sort_check.py` now also moves the bins into a different colour order before sorting, so a sorter with hardcoded bin positions would fail it.
- Worked on the grip. Working out the gripper's geometry from the URDF showed that its 4-bar pulls the jaws back as they open, so gripping at the cube's centre holds only the cube's top 15 mm (60 %). I tried gripping 6 mm lower (84 % of the cube) and letting go just above the bin walls (a 29 mm fall instead of 67 mm). Neither made a difference: in 10 alternating runs each, the lift test passed 9 times gripping low and 8 times at the centre, and the cubes landed no closer to the bin centres. So both came out again.
- The sorter now checks from the gripper's angle that the jaws closed on a cube and still hold it before letting go, and looks again when a jaw lands on the corner of a turned cube. In one test run a cube dropped mid-carry, the sorter reported it, and it picked and sorted the cube on the next cycle. `sort_check.py` now turns the cubes 0°, 25° and 45° from square.
- Wrote the code test-first: the IK, the cube and tag detection (on synthetic images), the grip geometry and the end-to-end check were each written and seen failing before the code that passes them.

</td>
</tr>
<tr>
<th align="left">Proof of progress (screenshots, links, photos)</th>
<td>

- [82cd20a](https://github.com/ThisNotDavid/airost-arm-sorting/commit/82cd20a): `exec.sh` and `move_to_xyz` fixes
- [b32a945](https://github.com/ThisNotDavid/airost-arm-sorting/commit/b32a945): RViz flicker fix
- [924710b](https://github.com/ThisNotDavid/airost-arm-sorting/commit/924710b): the move to ROS 2 Lyrical and Gazebo Jetty
- [7c4b656](https://github.com/ThisNotDavid/airost-arm-sorting/commit/7c4b656): the MoveIt config for the arm
- [748ea4c](https://github.com/ThisNotDavid/airost-arm-sorting/commit/748ea4c): sorting the cubes by detected colour
- [6bff794](https://github.com/ThisNotDavid/airost-arm-sorting/commit/6bff794): finding the bins and the camera pose from ArUco tags
- [3de1ed3](https://github.com/ThisNotDavid/airost-arm-sorting/commit/3de1ed3): checking the grasp and testing turned cubes
- Tests: `colcon test` passes 40/40. `sim_check.py` passes all 20 checks in most runs, but its cube lift is flaky (8 runs in 10). Before turned cubes, `sort_check.py` passed 11/11 for three different cube orders, each with the bins moved too, about 2 minutes each, with the cubes within 15 mm of the bin centres. With the cubes turned 0°, 25° and 45°, it passed 11/11 for seeds 4 and 1. Seed 5 failed twice: once a cube flew out of the jaws mid-swing and landed against a bin wall, where the gripper can't reach down beside it.
- In Gazebo the tags put the bins within 1.2 mm and 0.2° of where they really are, and the cubes within 1.7 mm.

The overhead camera at home. `detect_cubes()` finds all three cubes and their positions:

![The overhead camera image with each detected cube boxed and labelled with its colour and position](images/week3-overhead-detection.png)

The same camera with the bins moved out of the world's colour order. `camera_pose()` finds the camera from the two anchor tags, and `detect_bins()` finds each bin from its tag:

![The overhead camera image with the five ArUco tags outlined, each bin's detected centre crossed and labelled with its colour, tag ID and position, and the cubes boxed](images/week3-aruco-detection.png)

Gazebo after `sort_cubes.py` has finished: each cube is in the bin of its colour.

![Gazebo view of the arm at home with the red, green and blue cubes inside the red, green and blue bins](images/week3-gazebo-sorted.png)

RViz during a carry. The held cube (purple) is attached to the gripper, and MoveIt plans around the ground, the bins and the cubes (green). The orange arm is the MotionPlanning panel's goal marker.

![RViz showing the arm carrying a cube, with MoveIt's planning scene](images/week3-rviz-carry.png)

</td>
</tr>
<tr>
<th align="left">What challenges/problems are you encountering?</th>
<td>

- **Solved:** Gazebo Classic is end of life, and Lyrical no longer ships its ROS packages, so the simulation had to be ported to Gazebo Jetty.
- **Solved:** Gazebo's DART engine can't close the gripper's 4-bar loops. `gz_ros2_control` now drives the second finger, the rockers and the jaws through mimic joints. DART also locks a velocity-driven joint that starts exactly on its limit, so mimic joints get 0.01 rad of slack.
- **Solved:** with rigid contacts, the jaws' small real-world tilt (under 4°) let a held cube tip over (35°). The model keeps the jaws parallel, and the cube is now held with at most 3.5° of tilt.
- **Solved:** Lyrical has no gripper action controller, so the gripper uses a trajectory controller.
- **Worked around:** the second finger copies the first through a very stiff mimic servo. During fast arm moves the two fight, and the vibration walked a held cube along the jaws (11 mm in one fast swing, and once it dropped the blue cube beside its bin). The sorter now carries cubes at a third of its normal speed, and the cube moves under 0.5 mm over 8 swings. A separate servo per finger stopped the vibration, but the fingers then closed unevenly and tipped the cube, so I didn't keep it.
- **Solved:** a code review found two holes. The sorter reported success while a cube lay out of reach, and a run that crashed mid-carry left a phantom cube on the gripper in MoveIt, which blocked every later grasp. Both are fixed and covered by `sort_check.py`.
- **Solved:** RViz flickered on my laptop. Measuring showed RViz's 3D view resizing back and forth about 900 times a second, because GNOME's text scaling (1.12) gave Qt a fractional scale factor. The container now sets `QT_ENABLE_HIGHDPI_SCALING=0`.
- **Solved:** the first camera pose from the tags was nonsense. Gazebo maps a texture onto a box a quarter turn round, so every tag's corners came out one place off. The tag visuals are now turned 90°. Gazebo's default material also rendered the tags' white margin grey, so they use a matte one.
- **Solved:** OpenCV's sub-pixel corner refinement skewed the small bin tags by 2°, which is 2.5 mm at the bin's centre. I measured each refinement method on synthetic images with known answers, and the AprilTag method was best (0.2°).
- **Open:** `sim_check.py`'s cube lift fails 1 or 2 runs in 10, whether the jaws grip the cube low (1 in 10) or at its centre (2 in 10). In a failed run the cube tilts up to 25° or slides down the jaws. My first 3 runs failed 2 times, which looked like a problem that gripping lower then fixed. Running 10 of each, alternating, showed that was chance.
- **Partly solved:** a jaw that came down on the corner of a 45° cube stopped the arm, and the sorter then gave up, because MoveIt won't plan a move that starts inside an object. The sorter now removes that cube from MoveIt's scene and looks again. But the knock can push the cube out of reach (it did in 1 of the final 3 runs). The open jaws clear a 45° cube by only 0.85 mm a side, and a 5-axis arm can't turn its gripper to match the cube.
- **Open:** a held cube can rotate in the jaws during a carry (up to 49°, even at a third of normal speed) and roll up to 15 mm when it lands, close to the bin's 14.5 mm margin. Once a cube flew out of the jaws mid-swing. Logging every pose during a sort showed that the carry causes this, not the fall. Ruled out by measurement: the copied finger and jaws don't give way (they stay within 0.06° of their targets), the servo squeezes at its full torque, and the cube's contact stiffness makes no difference. Gripping more gently and damping the finger both made it worse. A lead to follow: the jaws meet the cube 2° off square, because the gripper sits 4.5 mm to the side of the arm's plane.
- **Open:** to tell the mentor that the project now runs ROS 2 Lyrical on Ubuntu 26.04 (in Docker), not the brief's Ubuntu 22.04, because Gazebo Classic is end of life.

</td>
</tr>
<tr>
<th align="left">What have you learnt this past week?</th>
<td>

- Porting from Gazebo Classic to Gazebo Jetty: `ros_gz_sim` starts the world and spawns the robot, `ros_gz_bridge` carries the clock and the camera images, and `gz_ros2_control` runs the controllers.
- The physics engine's limits shape the model: DART has no closed loops, rigid contacts need flat gripper pads, and a velocity-driven joint locks if it starts exactly on its limit.
- MoveIt's planning scene: adding collision objects, attaching a held object to the gripper so plans keep it clear of the bin walls, and why a stale attached object blocks every later plan.
- Colour detection with HSV thresholds and blob sizes, and turning a pixel into a position on the table with the camera's pinhole model.
- An analytic IK for a 5-DOF arm: with the wrist roll fixed, a top-down grasp is a two-link triangle in the arm's plane plus the base angle.
- Test-first development: writing each test and seeing it fail before writing the code that passes it.
- Debugging by measurement: counting the RViz window's resize events found the flicker's cause after guesses about the GPU and the display driver had failed.
- ArUco tags: detecting them, finding the camera's pose from known points with `solvePnP`, and casting a pixel's ray onto the table plane.
- Why one small tag seen face-on can't pin down the camera's tilt: a small tilt and a sideways shift look almost the same, so I used two tags far apart. Points on the table still come out right even when the camera's own position is 13 mm off.
- Why ArUco and not QR at this camera's resolution, and checking a detector for bias on synthetic images with known answers.
- How a 4-bar's coupler moves: the jaw stays parallel but rides the crank's arc, so it retracts 7 mm by the time it closes on a cube.
- Measuring before fixing: my first placement fix assumed the fall scattered the cubes. A pose log showed the cube was rotating in the jaws during the carry instead.
- A noisy simulation needs enough runs: 3 runs suggested gripping lower turned 1 pass into 7 out of 7, but 10 alternating runs of each gave 8 against 9.
- Reading the source to understand a number: `gz_ros2_control` reports the torque transmitted through a joint as its effort, not the commanded torque.

</td>
</tr>
<tr>
<th align="left">What is the plan for next week?</th>
<td>

- Start on the real hardware: calibrate a USB webcam (`camera_calibration`), give the STM32 firmware a UART command mode (USART1 with DMA and the IDLE-line interrupt), and write a ros2_control hardware plugin that sends it the joint angles.
- Record a demo video of the sort in Gazebo and RViz.
- On the real arm, check the same three things as last week, and also how far the real jaws turn as they open.

</td>
</tr>
</table>

## Week 4 (23 – 29 Nov 2026)

<table>
<tr>
<th align="left" width="28%">What progress have you achieved this past week?</th>
<td>

- Showed that the cube positions are not hardcoded, in four ways. The camera is the sorter's only source of cube positions.
- `sort_check.py` now puts the cubes at random spots anywhere in reach, not just in a random order on the lane. A new check compares where the camera finds each cube with where Gazebo put it.
- Tested the test: I made a copy of the sorter that uses the world file's cube positions instead of the camera, and `sort_check.py` failed it.
- The sort world's cubes now start at irregular spots instead of a straight lane, so the default demo doesn't look like fixed slots.
- The sorter publishes each look on `/overhead_camera/detections`, labelled with every cube's and bin's position and an arrow from the next cube to its bin. RViz shows it in a Detections panel. Moving a cube while the arm is busy sends the arm to the new spot on its next look.
- Fixed a bias in the cube positions. Away from the point under the camera, a cube's blob takes in its near side faces too, so its centre lies half a cube up, not on the top face. Mapping blobs at that height cut the error from 0.9–2.5 mm to 0.5–1.1 mm.
- Audited the code and fixed, test-first, three ways the sorter could stop early or report success with a cube not sorted. A red or green cube knocked behind the arm's base was ignored, because every blob there was taken to be the arm's blue gripper. A cube touching the outside of its own bin merged with the bin's blob and was ignored too. One cube that couldn't be picked used up every cycle, so the other two were never tried. Fixing the last one let the arm drop a cube onto one lying in the wrong bin, which hid it from the camera, so the sorter now refuses to drop into a bin that holds a cube of another colour.
- The detections image now darkens the part of the table the arm can't reach, worked out from the same IK test the sorter uses, and the overhead camera is drawn in Gazebo.
- Added the Fusion 360 export scripts to the repo, so the CAD-to-URDF step can be reproduced.
- Rewrote the README's installation as numbered steps with a demo section. The GPU is now optional.
- Wrote the final report (`docs/report/report.pdf`).
- Reviewed the code. The sorter now fails on a rejected gripper command, `cad_to_home.py` no longer deletes the meshes before it opens the zip, and duplicated or unused code is gone.

</td>
</tr>
<tr>
<th align="left">Proof of progress (screenshots, links, photos)</th>
<td>

- [08f0685](https://github.com/ThisNotDavid/airost-arm-sorting/commit/08f0685): random cube spots and the camera checked against ground truth
- [13a9855](https://github.com/ThisNotDavid/airost-arm-sorting/commit/13a9855): the new world start and the Detections panel
- Tests: `colcon test` passes 41/41. `sort_check.py` passed 14/14 for seeds 1 to 4. In all 15 measurements the camera found the cube within 1.1 mm of where Gazebo put it, and every sorted cube ended within about 12 mm of its bin's centre. Seed 5 failed 10/14: the red cube came out of the jaws mid-carry and landed against its bin's wall, the open problem from week 3.
- [cd2875d](https://github.com/ThisNotDavid/airost-arm-sorting/commit/cd2875d), [610e2cc](https://github.com/ThisNotDavid/airost-arm-sorting/commit/610e2cc), [52a4a87](https://github.com/ThisNotDavid/airost-arm-sorting/commit/52a4a87): the audit fixes. `colcon test` passes 42/42, with each new test seen failing first. With a red cube put in the blue bin, before the fix the arm tried red on all 6 cycles and never touched green or blue. After it, green was sorted, blue was held back with "the blue bin holds a cube of another colour", and the run ended with an error. After the fixes, `sort_check.py` passed 14/14 for all of seeds 1 to 5, with every cube within 14 mm of its bin's centre. Seed 5's pass is partly luck, because the cube that came out of the jaws earlier is a random event.
- The sorter with hardcoded cube positions, seed 4: 9/14. It closed its jaws on the empty spot six times ("missed the blue cube"), left every cube outside its bin, and never reported the cube put out of reach. The camera check still passed, because it runs the detector itself.
- The default world, with the green cube moved from (131, 92) mm to (170, 130) mm as the arm set off to pick the red one: the next look found it at (171, 131) mm, and all three cubes were sorted.
- [cf0c132](https://github.com/ThisNotDavid/airost-arm-sorting/commit/cf0c132): the Fusion 360 export scripts. They are the versions that made the zip in use.
- [3f048b7](https://github.com/ThisNotDavid/airost-arm-sorting/commit/3f048b7), [5a8e9f5](https://github.com/ThisNotDavid/airost-arm-sorting/commit/5a8e9f5): the optional GPU and the new installation steps. On a fresh clone with the image built from scratch, 45 tests pass, the demo sorts all three cubes with the GPU (50 s) and without it (51 s), swapping two bins works, and `sort_check.py 1` passes 14/14.
- [0440c80](https://github.com/ThisNotDavid/airost-arm-sorting/commit/0440c80): the final report, 17 pages.
- [fa58d47](https://github.com/ThisNotDavid/airost-arm-sorting/commit/fa58d47): the review fixes. `colcon test` passes 48/48, also in an image built from the new Dockerfile. `sort_check.py` passed 14/14 for seeds 1 to 4. `sim_check.py` passed 19/20 once, the cube lift failing with 40.6° of tilt, then 20/20 four times.

The sorter's first look. It picks the red cube first, and the green one is still at its starting spot:

![The overhead camera image with each cube circled and labelled with its position, each bin crossed, and an arrow from the red cube to the red bin](images/week4-detections-before.png)

Its next look, after the green cube was moved by hand. It finds the cube at the new spot and picks it next:

![The overhead camera image with the green cube at its new spot, labelled 171, 131 mm, and an arrow from it to the green bin](images/week4-detections-after.png)

The arm's reach on the same view. The bright half-ring is where a cube can be picked: its inner and outer edges are the arm's shortest and longest reach, and its flat edge is the waist's ±90° limit:

![The overhead camera image darkened outside a bright half-ring around the arm's base, with the three cubes inside the ring](images/week4-reach-overlay.png)

</td>
</tr>
<tr>
<th align="left">What challenges/problems are you encountering?</th>
<td>

- **Open:** a held cube can still come out of the jaws mid-carry (seed 5). It then lies against a bin wall, where MoveIt can't plan the open jaws down beside it, so every retry misses.
- **Solved:** two of the IK tests crashed on a gripper pointing exactly straight down, because rounding put the cosine at 1.0000000000000002, just outside `acos`'s range. The tests now clamp it.
- **Solved:** `image_view`'s `image_saver` saved nothing from the detections topic. It waits for a `camera_info` with exactly the same timestamp, and the sorter publishes one image per cycle with an older one. A small subscriber that writes every image does the job.
- **Solved:** a fix can open a new hole. Letting the arm skip a stuck cube let it bury that cube under a correct one, and only an end-to-end run with the cube placed by hand showed it.

</td>
</tr>
<tr>
<th align="left">What have you learnt this past week?</th>
<td>

- Testing the test: break the code on purpose in the way the test should catch (here, hardcoded cube positions), and check that it fails.
- A cube seen off the camera's axis shows its side faces, and because a cube is centrally symmetric, its outline is centred on the image of its centre.
- "Nothing left to sort" is only as true as the detector: every blob the detector drops on purpose is a place a cube can hide, so each rule for dropping one needs a test with a real cube there.

</td>
</tr>
<tr>
<th align="left">What is the plan for next week?</th>
<td>

- Record the demo video: Gazebo, and RViz with the Detections panel, with a cube moved mid-run.

</td>
</tr>
</table>
