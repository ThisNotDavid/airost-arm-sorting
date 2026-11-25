# AIROST 26/27 – Robotic Arm Automatic Object Sorting Simulation

A simulated 5-axis robotic arm in ROS 2 that detects the colour of a cube (red, green or blue) and places it in the matching bin, without hardcoding which cube goes where. The arm is an open-source design that I have also built and programmed on real hardware (see [Arm model](#arm-model)).

AIROST 26/27 internship, IoT/ROS track.

## Repository layout

```
.
├── cad/                        # Where the arm's Fusion 360 file goes (third-party, not in git, see cad/README.md)
├── docker/                     # Dockerfile + run script for the ROS 2 Lyrical environment
├── docs/                       # Weekly progress, project brief and documentation
├── src/                        # ROS 2 packages (colcon workspace source folder)
│   ├── fabri_arm_description/  # The arm: URDF from the CAD, RViz display, Gazebo simulation, sorting and checks
│   ├── fabri_arm_moveit_config/  # MoveIt 2 config for the arm: planning groups, limits, controllers
│   └── panda_move_to_xyz/      # MoveIt 2 node that moves the Panda's gripper to an XYZ target
└── tests/                      # Host-side tests for docker/run.sh
```

The repo root is also the colcon workspace. It is mounted into the container at `~/ws`, so `colcon build` output (`build/`, `install/`, `log/`) lands here and is ignored by git.

## Environment setup & installation

The project runs ROS 2 Lyrical Luth (the current LTS, supported to May 2031, on Ubuntu 26.04) with Gazebo Jetty and MoveIt 2.15. It runs in a Docker container, so the host can be any recent Ubuntu release. Development is done on Ubuntu 26.04 LTS. The brief suggests Ubuntu 22.04, which pairs with ROS 2 Humble and the end-of-life Gazebo Classic.

### Host prerequisites

1. **Docker**
   ```bash
   sudo apt install docker.io
   sudo usermod -aG docker $USER   # then reboot
   ```
2. **NVIDIA driver** (recommended for smooth Gazebo/RViz)
   ```bash
   sudo ubuntu-drivers install     # reboot, then check with: nvidia-smi
   ```
3. **NVIDIA Container Toolkit**
   ```bash
   curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
   curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list
   sudo apt update && sudo apt install -y nvidia-container-toolkit
   sudo nvidia-ctk runtime configure --runtime=docker
   sudo systemctl restart docker
   docker run --rm --gpus all ubuntu nvidia-smi   # should list your GPU
   ```
4. **xhost** (lets the container open GUI windows)
   ```bash
   sudo apt install x11-xserver-utils
   ```

No NVIDIA GPU? Remove `--gpus all` and the two `__NV_PRIME` / `__GLX` lines from `docker/run.sh`. Everything still runs, with software rendering.

### Build and start the container

```bash
git clone https://github.com/ThisNotDavid/airost-arm-sorting.git ~/airost_ws
cd ~/airost_ws
./docker/run.sh            # first run builds the image (~8 GB)
```

Run `./docker/run.sh` again in another terminal to open a second shell in the same container. To run a single command in the running container with ROS sourced, use `docker/exec.sh <command>`, for example `docker/exec.sh colcon build`. Use `./docker/run.sh rebuild` after changing the Dockerfile. It closes every shell in the running container and starts a fresh one from the new image.

Only `~/ws` (this repo) survives when the container stops. Add packages to the Dockerfile instead of installing them inside the container.

The container sets `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, so ROS 2 traffic stays on this computer and other people's nodes on the same network can't see or move yours. Remove that line from `docker/run.sh` if you need to talk to a robot over the network.

The image contains ROS 2 Lyrical desktop-full, MoveIt 2, Gazebo Jetty (gz-sim 10) with `ros_gz` and `gz_ros2_control`, ros2_control, cv_bridge and OpenCV.

### Verify the setup

Inside the container:

```bash
glxinfo -B | grep renderer    # should show your NVIDIA GPU
ros2 launch moveit_resources_panda_moveit_config demo.launch.py
```

In RViz, add the **MotionPlanning** display if it is missing (Add → moveit_ros_visualization → MotionPlanning), drag the goal marker and click **Plan & Execute**.

After changing `docker/run.sh`, run `tests/run_sh_test.sh` on the host. It checks the script with fake `docker` and `xhost` commands, so it needs no Docker.

## Development process

### Arm model

The arm is the open-source design "Brazo robótico Arduino DIY con control de smartphone 2023" from Cults3D. I built and programmed a physical version of it, with STM32 firmware and inverse-kinematics joystick control, for the UTM Robotic Arm Workshop 2025: [my-first-robotic-arm](https://github.com/ThisNotDavid/my-first-robotic-arm).

- **Joints:** 5 rotary joints (base yaw, shoulder, elbow, wrist roll, wrist pitch) plus a gripper. The upper arm and forearm are 12 cm each. The mentor approved 5 axes instead of the brief's 6.
- **URDF:** made from the Fusion 360 file, which the mentor approved instead of SolidWorks + sw2urdf. A script on Windows exports the CAD to `robotic_arm_description.zip`. [`cad_to_home.py`](src/fabri_arm_description/scripts/cad_to_home.py) then turns that into `fabri_arm_description`:
  - It moves every frame so that all joints at zero is the firmware's home pose (arm straight up). Each joint angle is then the servo angle minus a fixed offset.
  - It fixes the wrist joint names, which the export had swapped. The roll turns about the forearm and comes before the pitch.
  - It rebuilds the gripper's 4-bar linkage from the pin holes in the mesh. The real jaws turn at most 4° as they open. The model keeps them exactly parallel, because Gazebo's rigid contacts need flat pads to hold a cube.
- **Checked against the hardware:** a test runs the firmware's own inverse kinematics through the URDF. The link angles match exactly and the gripper points straight down. The CAD also shows two things the firmware model leaves out: the shoulder shaft sits 13.9 mm in front of the waist axis, and the forearm is 122.3 mm, not 120. Firmware targets land about 16 mm off on the real arm.
- **Licence:** the design is Cults "Private use", so neither the CAD nor any mesh made from it is in this repo. [cad/README.md](cad/README.md) says where to get the CAD. Without the meshes, the arm is drawn and simulated with boxes and a cylinder.

### Plan

Following the brief's recommended steps:

1. **Done:** launch a pre-built arm (Panda) in Gazebo and RViz.
2. **Done:** teleoperate the joints. This project's arm runs in RViz with a slider per joint, and in Gazebo with servo-like controllers.
3. **Done:** command the arm to XYZ coordinates through MoveIt, first the Panda (`panda_move_to_xyz`), then this arm (`fabri_arm_moveit_config`). With 5 joints the arm can't reach arbitrary 6-D poses. An analytic IK on the real CAD geometry turns each XYZ point into a top-down joint goal, and MoveIt plans it.
4. **Done:** colour-sorted pick and place. An overhead camera finds the cubes, and each cube's colour picks its bin. See [Sort the cubes](#sort-the-cubes).
5. **Done (optional extra):** the bins are found from ArUco tags, not fixed positions, and the camera's pose from two more tags. The same vision then works with a real webcam mounted anywhere above the table.

## Usage

### View the arm

Inside the container:

```bash
cd ~/ws && colcon build --packages-select fabri_arm_description
ros2 launch fabri_arm_description display.launch.py
```

RViz opens with a slider window for each joint. All sliders at zero is the firmware's home pose, with the arm straight up. The gripper slider opens the jaws from 0 (closed) to 0.72 rad (about 41 mm apart). The arm's STL meshes aren't in this repo because of the CAD licence. Without them the arm is drawn with boxes and a cylinder. [src/fabri_arm_description/meshes/README.md](src/fabri_arm_description/meshes/README.md) explains how to generate them from the CAD export.

`colcon test --packages-select fabri_arm_description` checks the URDF against the firmware's inverse kinematics.

### Move the Panda to an XYZ target

Inside the container, in two shells:

```bash
ros2 launch moveit_resources_panda_moveit_config demo.launch.py
ros2 run panda_move_to_xyz move_to_xyz --ros-args -p x:=0.4 -p y:=0.1 -p z:=0.4
```

The node asks MoveIt's `move_group` to plan and execute a move of the gripper to the target, in metres in the `panda_link0` frame, pointing straight down (`-p constrain_orientation:=false` drops that). It uses `move_group`'s action interface, the same one RViz's MotionPlanning panel uses.

### Simulate the arm

Inside the container:

```bash
ros2 launch fabri_arm_description sim.launch.py              # gui:=false runs without a window
ros2 run fabri_arm_description sim_check.py                  # in a second shell
```

Gazebo (Jetty, DART physics) opens with the arm at its home pose. Every joint is driven like a hobby servo: a PID turns the position target into torque, capped at the servo's stall torque (MG996R 1.0 N m, SG90 0.18 N m). DART can't close the gripper's 4-bar loops, so `gz_ros2_control` drives the other finger, the rockers and the jaws through their mimic joints, with the jaws kept parallel. `sim_check.py` runs the arm through 20 checks in about 3 minutes and prints PASS or FAIL for each:
- It holds still at home, and sweeps each joint to 80 % of its limits.
- It holds the worst gravity loads (arm level forward uses 59 % of the shoulder servo).
- It reaches the firmware's IK targets with the gripper pointing down.
- It opens and closes the gripper with the jaws upright.
- It picks a 25 mm cube off the ground, gripped the way `sort_cubes.py` grips, and holds it 6 cm up, nearly flat (the check allows 5° of tilt). This check is flaky: it passes about 9 runs in 10, and in a failed run the cube tilts up to 25° or slides down the jaws.

### Sort the cubes

Inside the container, in three shells:

```bash
ros2 launch fabri_arm_description sim.launch.py world:=sort   # Gazebo: the arm, 3 cubes, 3 bins, a camera
ros2 launch fabri_arm_moveit_config move_group.launch.py      # MoveIt, and RViz with the MotionPlanning panel
ros2 run fabri_arm_description sort_cubes.py
```

RViz's Detections panel shows what the camera found on each look. To see that cube positions aren't hardcoded, move a cube while the arm is busy, by dragging it in Gazebo or from a fourth shell. On its next look from home the sorter goes to the new spot:

```bash
gz service -s /world/sort/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 2000 \
  --req 'name: "green_cube", position: {x: 0.17, y: 0.13, z: 0.0135}'
```

The sort world has a red, a green and a blue 25 mm cube at irregular spots in reach, an open-topped bin of each colour, and a camera 0.8 m up (drawn in Gazebo, but too close to its own lens to see itself). The area the arm can pick from is shaded yellow in Gazebo, hidden from the overhead camera. ArUco tags lie flat on the table. Each bin has one beside it, whose ID gives the bin's colour (10 red, 11 green, 12 blue) and whose corners give its position and heading. Two anchor tags (0 and 1) lie at measured spots, and their 8 corners give the camera's pose through `solvePnP`. Neither the bins nor the camera has a hardcoded position, so a real webcam doesn't have to be mounted exactly. ArUco rather than QR because of the resolution: from 0.8 m a pixel is about 1.3 mm, so a 40 mm QR code gets 1.4 px per module and can't be read, while a 4×4 ArUco tag gets 5 px per cell.

`sort_cubes.py` exits with an error if a bin is missing or out of reach. It then repeats until the camera sees no cube left, and exits with an error naming any cube it can't reach:
1. It goes home and takes an image. The first image also gives the camera's pose and the bins. OpenCV thresholds each colour in HSV, blanks out the bin of that colour (so a cube already in its bin is ignored, but one dropped against its outside is still seen), and keeps blobs the size of a cube.
2. Each blob's centre, cast through the measured camera pose onto the plane half a cube up, gives the cube's position to within about 1 mm. Half a cube up, because away from the point under the camera the blob takes in the near side faces too, and a cube's outline is centred on the image of its centre. The bins come out within about 1 mm.
3. An analytic IK, the firmware's triangle on the real CAD geometry, turns each point into joint angles with the gripper pointing down. MoveIt plans each move around the ground, the bins and the cubes.
4. The arm picks the cube, with the held cube attached to the gripper in MoveIt so it clears the bin walls, and drops it in the bin of the **detected** colour. Nothing in the code says which cube goes where. The gripper's angle after closing shows whether the jaws stopped on a cube, and if they didn't, or the cube drops on the way, the arm looks again.

Each look is published on `/overhead_camera/detections`: the camera image with every cube and bin labelled with the position the sorter found, and an arrow from the cube it picks next to the bin its colour chose. The part of the table the arm can't reach is darkened: every pixel, cast to a cube's centre height, is put through the same IK test the sorter puts each cube to.

`ros2 run fabri_arm_description sort_check.py [seed]`, with the first two shells running, tests the whole thing. It puts the cubes at random spots in reach, turned 0°, 25° and 45° from square (the 5-axis arm can't turn its gripper to match, and a 45° cube is 35.4 mm across against the jaws' 37.1 mm), and checks that the camera finds each one within 1.5 mm of where Gazebo put it. The camera is the sorter's only source of cube positions. It moves the bins into a different colour order from the world's (so hardcoded bin positions would fail), leaves in MoveIt what a crashed run would (a cube still on the gripper), runs `sort_cubes.py`, then uses Gazebo's ground truth to check that every cube landed inside the bin of its colour. Some seeds fail on a real limit: the open jaws clear a 45° cube by only 0.85 mm a side, so a jaw can land on its corner and knock the cube, sometimes out of reach. Last, it puts one cube out of reach and checks that `sort_cubes.py` fails instead of reporting nothing left to sort (14 checks, about 2 minutes). Add `gui:=false` and `rviz:=false` to run it headless. The camera still renders, through the GPU.

## Weekly progress

See [docs/weekly-progress.md](docs/weekly-progress.md).
