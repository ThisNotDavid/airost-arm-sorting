# AIROST 26/27 – Robotic Arm Automatic Object Sorting Simulation

A simulated 5-axis robotic arm in ROS 2 that detects the colour of a cube (red, green or blue) and places it in the matching bin, without hardcoding which cube goes where. The arm is an open-source design that I have also built and programmed on real hardware (see [Arm model](#arm-model)).

AIROST 26/27 internship, IoT/ROS track. The final report is [docs/report/report.pdf](docs/report/report.pdf).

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

## Installation

Everything runs in a Docker container with Ubuntu 26.04, ROS 2 Lyrical Luth (the current LTS, supported to May 2031), Gazebo Jetty and MoveIt 2.15. The host needs only Docker, so it doesn't have to run the Ubuntu 22.04 the brief suggests, which pairs with ROS 2 Humble and the end-of-life Gazebo Classic.

### What you need

- Linux with an X11 or Wayland desktop. Tested on Ubuntu 26.04.
- Docker Engine. Docker Desktop for Linux won't work, because it runs containers in a VM, without the host network, the X11 socket or the GPU.
- About 10 GB of free disk for the image.
- An NVIDIA GPU is optional. Without one, everything renders in software. The headless demo sorted the cubes just as fast (51 s against 50 s), but the Gazebo and RViz windows are less smooth.

### 1. Install Docker

```bash
sudo apt install docker.io
sudo usermod -aG docker $USER
```

Log out and back in, so the new group applies, then check:

```bash
docker run --rm hello-world     # prints "Hello from Docker!"
```

### 2. NVIDIA GPU only: driver and Container Toolkit

Skip this step without an NVIDIA GPU.

```bash
sudo ubuntu-drivers install     # reboot, then check with: nvidia-smi
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list
sudo apt update && sudo apt install -y nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
docker run --rm --gpus all ubuntu nvidia-smi   # should list your GPU
```

Once that last command lists your GPU, `docker/run.sh` passes the GPU into the container by itself.

### 3. Let the container open windows

```bash
sudo apt install x11-xserver-utils
```

This installs `xhost`, which `run.sh` uses to let only your own user open windows from the container. It works under Wayland too.

### 4. Clone and start the container

```bash
git clone https://github.com/ThisNotDavid/airost-arm-sorting.git ~/airost_ws
cd ~/airost_ws
./docker/run.sh
```

Any folder works, because `run.sh` mounts the repo it sits in as `~/ws`. The first run builds the image: about 12 minutes on the dev laptop, most of it downloading. Then you get a shell in the container, with a prompt like `david@<host>:~/ws$`. The user inside is always called `david`, but it has your user ID, so the files it writes in the repo are yours.

### 5. Build the workspace

Inside the container:

```bash
colcon build
source install/setup.bash
```

This takes about a few seconds and ends with `Summary: 3 packages finished`. New shells source `install/setup.bash` by themselves.

### 6. Check it

```bash
glxinfo -B | grep renderer      # your NVIDIA GPU, or llvmpipe without one
colcon test --packages-select fabri_arm_description && colcon test-result --verbose
```

The tests check the URDF against the inverse kinematics in the real arm's firmware, and the camera detection on synthetic images. The last line should read `Summary: 45 tests, 0 errors, 0 failures, 0 skipped`.

A fresh clone has no meshes for the arm, because the CAD's licence doesn't allow publishing them (see [cad/README.md](cad/README.md)). The arm is then drawn and simulated with boxes and a cylinder, and everything still runs. [src/fabri_arm_description/meshes/README.md](src/fabri_arm_description/meshes/README.md) explains how to make them from the CAD.

Optionally, try MoveIt with the Panda arm, the first step of the brief's suggested order:

```bash
ros2 launch moveit_resources_panda_moveit_config demo.launch.py
```

In RViz, add the **MotionPlanning** display if it is missing (Add → moveit_ros_visualization → MotionPlanning), drag the goal marker and click **Plan & Execute**.

Next: [run the demo](#run-the-demo).

### If a step fails

| What you see | What to do |
|---|---|
| The first build stops at `rosdep update` with `The read operation timed out` | A network blip. Run `./docker/run.sh` again. The finished steps are cached, so it carries on from there. |
| `permission denied while trying to connect to the Docker daemon socket` | You aren't in the `docker` group yet. Log out and back in. |
| `could not connect to display`, `unable to open display` or `Authorization required` | Install `xhost` (step 3), and start `run.sh` from a terminal on the desktop, not over SSH. |
| `Package 'fabri_arm_description' not found` | Build and source the workspace (step 5). |
| `glxinfo` shows `llvmpipe` on a computer with an NVIDIA GPU | Set up the Container Toolkit (step 2), close every shell in the container, then run `./docker/run.sh` again. |
| `groups: cannot find name for group ID …` when a shell starts, or ros2_control warning that it can't enable FIFO real-time scheduling | Harmless. |

### Day to day

Run `./docker/run.sh` again in another terminal to open a second shell in the same container. To run a single command in the running container with ROS sourced, use `docker/exec.sh <command>`, for example `docker/exec.sh colcon build`. Use `./docker/run.sh rebuild` after changing the Dockerfile. It closes every shell in the running container and starts a fresh one from the new image.

Only `~/ws` (this repo) survives when the container stops. Add packages to the Dockerfile instead of installing them inside the container.

The container sets `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, so ROS 2 traffic stays on this computer and other people's nodes on the same network can't see or move yours. Remove that line from `docker/run.sh` if you need to talk to a robot over the network.

The image contains ROS 2 Lyrical desktop-full, MoveIt 2, Gazebo Jetty (gz-sim 10) with `ros_gz` and `gz_ros2_control`, ros2_control, cv_bridge and OpenCV. To remove it, and free its 10 GB, run `docker image rm airost-lyrical`.

After changing `docker/run.sh`, run `tests/run_sh_test.sh` on the host. It checks the script with fake `docker` and `xhost` commands, so it needs no Docker.

## Run the demo

The arm sorts a red, a green and a blue cube into the bins of their colours. An overhead camera finds the cubes, and each bin is found from the ArUco tag beside it.

Open three terminals in the repo folder and run `./docker/run.sh` in each. They all open a shell in the same container. Then run one command per terminal, in this order:

```bash
ros2 launch fabri_arm_description sim.launch.py world:=sort   # terminal 1: Gazebo
ros2 launch fabri_arm_moveit_config move_group.launch.py      # terminal 2: MoveIt and RViz
ros2 run fabri_arm_description sort_cubes.py                  # terminal 3: the sorter
```

The sorter waits up to a minute for MoveIt, so you can start it straight away.

What you should see:
- **Gazebo:** the arm, three 25 mm cubes, three open-topped bins, each with an ArUco tag beside it, and two anchor tags. The area the arm can pick from is shaded yellow (the camera doesn't see the shading).
- **RViz:** the arm and its planning scene, the bins and cubes as MoveIt sees them. The **Detections** panel shows each image the sorter takes, with every cube and bin labelled with the position it found and an arrow from the next cube to its bin.
- **Terminal 3:** a line for each cube it picks, then `no cubes left to sort`, and it exits with status 0. It takes about a minute:

```
[INFO] [...] [sort_cubes]: cycle 1: red cube at (0.196, 0.042) m -> red bin at (0.055, -0.202) m
[INFO] [...] [sort_cubes]: cycle 2: green cube at (0.132, 0.092) m -> green bin at (0.135, -0.161) m
[INFO] [...] [sort_cubes]: cycle 3: blue cube at (0.129, 0.023) m -> blue bin at (0.190, -0.089) m
[INFO] [...] [sort_cubes]: no cubes left to sort
```

### Show that nothing is hardcoded

**Move a cube.** While the arm is busy with another cube, drag one in Gazebo, or move it from a fourth terminal. On its next look the sorter goes to the new spot:

```bash
gz service -s /world/sort/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 2000 \
  --req 'name: "green_cube", position: {x: 0.17, y: 0.13, z: 0.0135}'
```

**Swap two bins.** With terminals 1 and 2 running, and before you start the sorter, swap the red and blue bins from terminal 3. Each tag is part of its bin, so it moves too:

```bash
gz service -s /world/sort/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 2000 \
  --req 'name: "red_bin", position: {x: 0.190325, y: -0.08875}, orientation: {z: -0.21644, w: 0.9763}'
gz service -s /world/sort/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 2000 \
  --req 'name: "blue_bin", position: {x: 0.054352, y: -0.202844}, orientation: {z: -0.60876, w: 0.79335}'
ros2 run fabri_arm_description sort_cubes.py
```

Each cube still goes into the bin of its own colour, now in its new place.

### Run it again

Gazebo doesn't put the cubes back. Stop terminals 1 and 2 with Ctrl+C, then run all three commands again. Restart MoveIt as well as Gazebo, or its first move fails.

### Test it automatically

With terminals 1 and 2 running, and the sorter stopped, run:

```bash
ros2 run fabri_arm_description sort_check.py 1     # 1 is the random seed, try any number
```

In about a minute it prints PASS or FAIL for 14 checks. It puts the cubes at random spots in reach, turned up to 45°, checks that the camera finds each within 1.5 mm of where Gazebo put it, moves the bins into a different colour order, runs the sorter, and checks with Gazebo's ground truth that every cube is in the bin of its colour. A seed can occasionally fail on a real limit of the gripper: a held cube can slip out of the jaws mid-carry, or a jaw can land on the corner of a cube turned 45°. [How the sorter works](#how-the-sorter-works) has the details.

To run the demo or the check without windows, add `gui:=false` to terminal 1 and `rviz:=false` to terminal 2.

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
4. **Done:** colour-sorted pick and place. An overhead camera finds the cubes, and each cube's colour picks its bin. See [Run the demo](#run-the-demo) and [How the sorter works](#how-the-sorter-works).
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

### How the sorter works

The sort world has a red, a green and a blue 25 mm cube at irregular spots in reach, an open-topped bin of each colour, and a camera 0.8 m up (drawn in Gazebo, but too close to its own lens to see itself). The area the arm can pick from is shaded yellow in Gazebo, hidden from the overhead camera. ArUco tags lie flat on the table. Each bin has one beside it, whose ID gives the bin's colour (10 red, 11 green, 12 blue) and whose corners give its position and heading. Two anchor tags (0 and 1) lie at measured spots, and their 8 corners give the camera's pose through `solvePnP`. Neither the bins nor the camera has a hardcoded position, so a real webcam doesn't have to be mounted exactly. ArUco rather than QR because of the resolution: from 0.8 m a pixel is about 1.3 mm, so a 40 mm QR code gets 1.4 px per module and can't be read, while a 4×4 ArUco tag gets 5 px per cell.

`sort_cubes.py` exits with an error if a bin is missing or out of reach. It then repeats until the camera sees no cube left, and exits with an error naming any cube it can't reach:
1. It goes home and takes an image. The first image also gives the camera's pose and the bins. OpenCV thresholds each colour in HSV, blanks out the bin of that colour (so a cube already in its bin is ignored, but one dropped against its outside is still seen), and keeps blobs the size of a cube.
2. Each blob's centre, cast through the measured camera pose onto the plane half a cube up, gives the cube's position to within about 1 mm. Half a cube up, because away from the point under the camera the blob takes in the near side faces too, and a cube's outline is centred on the image of its centre. The bins come out within about 1 mm.
3. An analytic IK, the firmware's triangle on the real CAD geometry, turns each point into joint angles with the gripper pointing down. MoveIt plans each move around the ground, the bins and the cubes.
4. The arm picks the cube, with the held cube attached to the gripper in MoveIt so it clears the bin walls, and drops it in the bin of the **detected** colour. Nothing in the code says which cube goes where. The gripper's angle after closing shows whether the jaws stopped on a cube, and if they didn't, or the cube drops on the way, the arm looks again.

Each look is published on `/overhead_camera/detections`: the camera image with every cube and bin labelled with the position the sorter found, and an arrow from the cube it picks next to the bin its colour chose. The part of the table the arm can't reach is darkened: every pixel, cast to a cube's centre height, is put through the same IK test the sorter puts each cube to.

`ros2 run fabri_arm_description sort_check.py [seed]`, with the first two shells running, tests the whole thing. It puts the cubes at random spots in reach, turned 0°, 25° and 45° from square (the 5-axis arm can't turn its gripper to match, and a 45° cube is 35.4 mm across against the jaws' 37.1 mm), and checks that the camera finds each one within 1.5 mm of where Gazebo put it. The camera is the sorter's only source of cube positions. It moves the bins into a different colour order from the world's (so hardcoded bin positions would fail), leaves in MoveIt what a crashed run would (a cube still on the gripper), runs `sort_cubes.py`, then uses Gazebo's ground truth to check that every cube landed inside the bin of its colour. Some seeds fail on a real limit: the open jaws clear a 45° cube by only 0.85 mm a side, so a jaw can land on its corner and knock the cube, sometimes out of reach. Last, it puts one cube out of reach and checks that `sort_cubes.py` fails instead of reporting nothing left to sort (14 checks, about a minute).

## Weekly progress

See [docs/weekly-progress.md](docs/weekly-progress.md).
