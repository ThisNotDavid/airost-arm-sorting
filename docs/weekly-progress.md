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
- The design's licence is Cults "Private use", so the CAD file stays out of this public repo. `cad/README.md` says where to get it.

**What to do next**
- Teleoperate the joints (RViz sliders, rqt) to understand the arm's degrees of freedom.
- Write a MoveIt script (Python or C++) to send the arm to given XYZ coordinates.
- Export the arm from Fusion 360 to URDF, and build the test environment (3 colour bins, 3 coloured cubes).

**Blockers**
- The URDF needs meshes, but the CAD licence doesn't allow sharing anything made from it in this public repo. Options: simple shapes (boxes and cylinders), a private repo, or the designer's permission.
