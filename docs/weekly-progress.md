# Weekly Progress

## Week 1 (27 Oct – 7 Nov 2026)

**What I did**
- Set up a ROS 2 Humble development environment in Docker on Ubuntu 26.10 (ROS 2 has no packages for 26.10). Image includes MoveIt 2, Gazebo 11, ros2_control and OpenCV.
- Enabled NVIDIA GPU passthrough to the container (RTX 4050). RViz renders on the GPU at about 30 fps.
- Ran the MoveIt Panda demo and verified motion planning by planning and executing moves to target poses in RViz.

**What to do next**
- Teleoperate the joints (RViz sliders, rqt) to understand the arm's degrees of freedom.
- Write a MoveIt script (Python or C++) to send the arm to given XYZ coordinates.
- Start the arm CAD and test environment (3 colour bins, 3 coloured cubes) and export to URDF.

**Blockers**
- Waiting for mentor confirmation on whether the arm can be exported from existing Fusion 360 CAD, or must be redone in SolidWorks with sw2urdf.

## Week 2 (8 – 15 Nov 2026)

**What I did**
- Reviewed and hardened the Docker setup. ROS 2 traffic now stays on the laptop (`ROS_LOCALHOST_ONLY=1`), only my own user can open windows on the display, and `./docker/run.sh rebuild` now replaces the running container instead of reattaching to the old one. Added `tests/run_sh_test.sh` to check this without Docker.
- Rebuilt the image on Ubuntu 26.04 LTS and verified it end to end: GPU rendering, the Panda demo in RViz, a second terminal attaching to the same container, and a rebuild.
- Chose the arm: the open-source Cults3D design I built and programmed for the UTM Robotic Arm Workshop 2025 ([my-first-robotic-arm](https://github.com/ThisNotDavid/my-first-robotic-arm)). It has 5 rotary joints (base yaw, shoulder, elbow, wrist roll, wrist pitch) plus a gripper, with a 12 cm upper arm and forearm.
- Mentor approved exporting the URDF from Fusion 360 instead of SolidWorks + sw2urdf, and a 5-axis arm instead of 6-axis. This clears Week 1's blocker.
- Wrote a MoveIt 2 node, `panda_move_to_xyz`, that moves the Panda's gripper to an XYZ target, pointing straight down. It drives `move_group` through its action interface, since MoveIt's Python API isn't packaged for Humble. Added `docker/exec.sh` to run one command in the running container.
- The design's licence is Cults "Private use", so the CAD file stays out of this public repo. `cad/README.md` says where to get it.
- Built the arm's ROS 2 package, `fabri_arm_description`. The URDF is generated from the Fusion 360 file: a script on Windows exports it, and `cad_to_home.py` converts that export.
  - All joints at zero is the firmware's home pose, and every joint angle is the servo angle minus a fixed offset. Limits come from the servo ranges.
  - A test runs the firmware's inverse kinematics through the URDF: link angles match exactly and the gripper points straight down.
  - The CAD showed the export had swapped the wrist roll and pitch names, and that the roll comes first.
  - It also showed two offsets the firmware ignores: the shoulder shaft is 13.9 mm in front of the base axis and the forearm is 122.3 mm long. Firmware targets land about 16 mm off on the real arm.
- Viewed the arm in RViz with a slider per joint (the brief's teleoperation step).
- Simulated the arm in Gazebo Classic with servo-like control: a PID per joint with torque capped at the MG996R and SG90 stall torque. `sim_check.py` passes all 20 checks. The arm holds still, reaches its joint limits and holds the worst gravity load at 58 % of the shoulder servo's torque. It hits the firmware's targets with the gripper pointing down, and picks up and holds a 25 mm cube.
- Fixed the cube tilting in the gripper. The export's simplified collision shape filled the gaps between the base legs, and its fingers closed in a V. The gripper is now modelled as its real 4-bar linkage, rebuilt from the pin holes in the mesh, so the cube is held flat (under 1° of tilt).
- Meshes stay on my laptop and are git-ignored. Anyone cloning the repo gets the same arm drawn and simulated with boxes and a cylinder. This settles last week's licence blocker for now.

**What to do next**
- Set up MoveIt for this arm (`fabri_arm_moveit_config`). With 5 joints it can't reach every 6-D pose, so use position-only IK and top-down grasps.
- Send this arm to given XYZ coordinates through MoveIt, as `panda_move_to_xyz` does for the Panda.
- Build the test environment in Gazebo: 3 colour bins, 3 coloured cubes and a camera.
- On the real arm, check three things the sim assumes: which way the wrist roll servo turns, how the gripper servo angle maps to jaw opening, and that wrist pitch at 90° puts the gripper in line with the forearm.

**Blockers**
- None. To check with the mentor: is it fine that the public repo shows the arm as simple shapes (the real meshes can't be shared)?

## Week 3 (16 – 22 Nov 2026)

**What I did**
- Moved the whole stack to the latest releases: ROS 2 Lyrical Luth (LTS to 2031, on Ubuntu 26.04, the same as my laptop), Gazebo Jetty and MoveIt 2.15. Gazebo Classic is end of life, and Lyrical no longer ships its ROS packages.
- Ported the arm's simulation to Gazebo Jetty, using the existing `sim_check.py` as the spec. All 20 checks pass, and the joints track more tightly than before (0.1° instead of up to 1°). What changed:
  - Gazebo's DART engine can't close the gripper's 4-bar loops, so `gz_ros2_control` now drives the other finger, the rockers and the jaws through mimic joints.
  - With rigid contacts, the jaws' small real-world tilt (under 4°) let a held cube tip over, so the model keeps the jaws parallel. The cube is now held with at most 3.5° of tilt (it was tipping 35°).
  - The gripper uses a trajectory controller, because Lyrical has no gripper action controller. DART locks a velocity-driven joint that starts exactly on its limit, so mimic joints get 0.01 rad of slack.
  - The second finger copies the first through a very stiff mimic servo. During fast arm moves the two fight, and the vibration walks a held cube along the jaws (11 mm in one fast swing, and once it dropped the blue cube beside its bin). The sorter now carries cubes at a third of its normal speed, and the cube moves under 0.5 mm over 8 swings. A separate servo per finger stopped the vibration, but the fingers then closed unevenly and tipped the cube, so I didn't keep it.
- Wrote an analytic IK on the real CAD geometry (the firmware's triangle, plus the 13.9 mm shoulder offset, the 122.3 mm forearm and the TCP's 4.5 mm side offset). A test checks it against the URDF: every target lands within 1 mm with the gripper pointing down. The firmware's version was 16 mm off.
- Set up MoveIt for the arm (`fabri_arm_moveit_config`): planning groups, collision pairs from `collisions_updater`, limits and controllers.
- Built the test environment: a red, a green and a blue cube on a loading lane, three bins of matching colours, and an overhead camera.
- Wrote `sort_cubes.py`:
  - OpenCV finds each cube and its colour.
  - The colour picks the bin, with no cube-to-bin mapping in the code.
  - MoveIt plans each move around the bins, with the held cube attached to the gripper.
- Wrote `sort_check.py`, which shuffles the cubes into a random order, runs the sorter and checks with Gazebo's ground truth that every cube is in its own bin. On the final code it passes 10/10 for three different orders. Each run takes about 2 minutes and lands the cubes within 14 mm of the bin centres.
- A code review found two holes, now fixed and covered by `sort_check.py`:
  - The sorter reported success while a cube lay out of reach. It now names the cube and exits with an error.
  - A run that crashed mid-carry left a phantom cube on the gripper in MoveIt, which blocked every later grasp. The sorter now clears MoveIt's scene first.
- Wrote the code test-first: the IK, the detection (on synthetic images) and the end-to-end check were each written and seen failing before the code that passes them.

**What to do next**
- Optional extra: find the bins from ArUco markers instead of their fixed positions.
- Record a demo video of the sort in Gazebo and RViz.
- On the real arm, check the same three things as last week, and also how far the real jaws turn as they open.

**Blockers**
- None. To tell the mentor: the brief says Ubuntu 22.04, but the project now runs ROS 2 Lyrical on Ubuntu 26.04 (in Docker), because Gazebo Classic is end of life.
