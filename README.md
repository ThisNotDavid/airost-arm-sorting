# AIROST 26/27 – Robotic Arm Automatic Object Sorting Simulation

A simulated 5-axis robotic arm in ROS 2 that detects the colour of a cube (red, green or blue) and places it in the matching bin, without hardcoding which cube goes where. The arm is an open-source design that I have also built and programmed on real hardware (see [Arm model](#arm-model)).

AIROST 26/27 internship, IoT/ROS track.

## Repository layout

```
.
├── cad/                 # Where the arm's Fusion 360 file goes (third-party, not in git, see cad/README.md)
├── docker/              # Dockerfile + run script for the ROS 2 Humble environment
├── docs/                # Weekly progress, project brief and documentation
├── src/                 # ROS 2 packages (colcon workspace source folder)
└── tests/               # Host-side tests for docker/run.sh
```

The repo root is also the colcon workspace. It is mounted into the container at `~/ws`, so `colcon build` output (`build/`, `install/`, `log/`) lands here and is ignored by git.

## Environment setup & installation

The project targets ROS 2 Humble (Ubuntu 22.04). It runs in a Docker container, so the host can be any recent Ubuntu release. Development is done on Ubuntu 26.04 LTS.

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
./docker/run.sh            # first run builds the image (~6 GB)
```

Run `./docker/run.sh` again in another terminal to open a second shell in the same container. Use `./docker/run.sh rebuild` after changing the Dockerfile. It closes every shell in the running container and starts a fresh one from the new image.

Only `~/ws` (this repo) survives when the container stops. Add packages to the Dockerfile instead of installing them inside the container.

The container sets `ROS_LOCALHOST_ONLY=1`, so ROS 2 traffic stays on this computer and other people's nodes on the same network can't see or move yours. Remove that line from `docker/run.sh` if you need to talk to a robot over the network.

The image contains ROS 2 Humble desktop-full, MoveIt 2, Gazebo 11 (Classic), ros2_control, cv_bridge and OpenCV.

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
- **URDF:** exported from the Fusion 360 file. The mentor approved this instead of SolidWorks + sw2urdf.
- **Licence:** the design is Cults "Private use", so the CAD is not in this repo. [cad/README.md](cad/README.md) says where to get it.

### Plan

Following the brief's recommended steps:

1. Launch a pre-built arm (Panda) in Gazebo and RViz.
2. Teleoperate the joints with RViz sliders or rqt to understand the degrees of freedom.
3. Command the arm to XYZ coordinates through MoveIt.
4. Combine the moves into colour-sorted pick and place, then swap in this project's arm.

## Usage

_To be filled in once the sorting pipeline runs._

## Weekly progress

See [docs/weekly-progress.md](docs/weekly-progress.md).
