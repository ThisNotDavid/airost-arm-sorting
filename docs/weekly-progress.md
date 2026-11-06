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
