# AIROST 26/27 – Robotic Arm Automatic Object Sorting Simulation

A simulated 5-axis robotic arm in ROS 2 that detects the colour of a cube (red, green or blue) and places it in the matching bin, without hardcoding which cube goes where. The arm is an open-source design that I have also built and programmed on real hardware (see [Arm model](#arm-model)).

AIROST 26/27 internship, IoT/ROS track. The final report is [docs/report/report.pdf](docs/report/report.pdf).

## Repository layout

```
.
├── cad/                        # CAD export scripts, and where the arm's Fusion 360 file goes (third-party, not in git)
├── docker/                     # Dockerfile + run script for the ROS 2 Lyrical environment
├── docs/                       # Weekly progress, project brief and final report
├── firmware/                   # STM32 firmware: arm/ for the real arm's Blue Pill, rc/ for its wireless remote
├── src/                        # ROS 2 packages (colcon workspace source folder)
│   ├── fabri_arm_description/  # The arm: URDF from the CAD, RViz display, Gazebo simulation, sorting and checks
│   ├── fabri_arm_moveit_config/  # MoveIt 2 config for the arm: planning groups, limits, controllers
│   └── panda_move_to_xyz/      # MoveIt 2 node that moves the Panda's gripper to an XYZ target
└── tests/                      # Host-side tests for docker/run.sh and the arm firmware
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

This takes a few seconds and ends with `Summary: 3 packages finished`. New shells source `install/setup.bash` by themselves.

### 6. Check it

```bash
glxinfo -B | grep renderer      # your NVIDIA GPU, or llvmpipe without one
colcon test --packages-select fabri_arm_description && colcon test-result --verbose
```

The tests check the URDF against the inverse kinematics in the real arm's firmware, and the camera detection on synthetic images. The last line should read `Summary: 48 tests, 0 errors, 0 failures, 0 skipped`.

A fresh clone has no meshes for the arm, because the CAD's licence doesn't allow publishing them (see [cad/README.md](cad/README.md)). The arm is then drawn and simulated with boxes and a cylinder, and everything still runs. [src/fabri_arm_description/meshes/README.md](src/fabri_arm_description/meshes/README.md) explains how to make them from the CAD.

Next: [run the demo](#run-the-demo).

### If a step fails

| What you see | What to do |
|---|---|
| `permission denied while trying to connect to the Docker daemon socket` | You aren't in the `docker` group yet. Log out and back in. |
| `could not connect to display`, `unable to open display` or `Authorization required` | Install `xhost` (step 3), and start `run.sh` from a terminal on the desktop, not over SSH. |
| `Package 'fabri_arm_description' not found` | Build and source the workspace (step 5). |
| `glxinfo` shows `llvmpipe` on a computer with an NVIDIA GPU | Set up the Container Toolkit (step 2), close every shell in the container, then run `./docker/run.sh` again. |
| `groups: cannot find name for group ID …` when a shell starts, or ros2_control warning that it can't enable FIFO real-time scheduling | Harmless. |

### Day to day

Run `./docker/run.sh` again in another terminal to open a second shell in the same container. To run a single command in the running container with ROS sourced, use `docker/exec.sh <command>`, for example `docker/exec.sh colcon build`. Use `./docker/run.sh rebuild` after changing the Dockerfile. It closes every shell in the running container and starts a fresh one from the new image.

Only `~/ws` (this repo) survives when the container stops. Add packages to the Dockerfile instead of installing them inside the container.

The container sets `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, so ROS 2 traffic stays on this computer and other people's nodes on the same network can't see or move yours. Remove that line from `docker/run.sh` if you need to talk to a robot over the network.

To remove the image, and free its 10 GB, run `docker image rm airost-lyrical`.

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
- **RViz:** the arm and its planning scene, the bins and cubes as MoveIt sees them. The **Detections** panel shows each image the sorter takes (topic `/overhead_camera/detections`), with every cube and bin labelled with the position it found and an arrow from the next cube to its bin.
- **Terminal 3:** a line for each cube it picks, then `no cubes left to sort`, and it exits with status 0. It takes about a minute, or about 2 minutes with the meshes:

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

It prints PASS or FAIL for 14 checks, in about a minute (over 2 minutes with the meshes). It:
- puts the cubes at random spots in reach, turned 0°, 25° and 45° from square, and checks that the camera finds each within 1.5 mm of where Gazebo put it. The camera is the sorter's only source of cube positions.
- moves the bins into a different colour order from the world's, so hardcoded bin positions would fail.
- leaves in MoveIt what a crashed run would (a cube still on the gripper), runs `sort_cubes.py`, then uses Gazebo's ground truth to check that every cube landed inside the bin of its colour.
- puts one cube out of reach and checks that `sort_cubes.py` fails instead of reporting nothing left to sort.

A seed can occasionally fail on a real limit of the gripper. A held cube can slip out of the jaws mid-carry. The 5-axis arm also can't turn its gripper to match a turned cube, and a 45° cube is 35.4 mm across against the jaws' 37.1 mm, so a jaw can land on its corner and knock it, sometimes out of reach.

To run the demo or the check without windows, add `gui:=false` to terminal 1 and `rviz:=false` to terminal 2.

## Development process

### Arm model

The arm is the open-source design "Brazo robótico Arduino DIY con control de smartphone 2023" from Cults3D. I built and programmed a physical version of it, with STM32 firmware and inverse-kinematics joystick control, for the UTM Robotic Arm Workshop 2025: [my-first-robotic-arm](https://github.com/ThisNotDavid/my-first-robotic-arm).

- **Joints:** 5 rotary joints (base yaw, shoulder, elbow, wrist roll, wrist pitch) plus a gripper. The upper arm and forearm are 12 cm each. The mentor approved 5 axes instead of the brief's 6.
- **URDF:** made from the Fusion 360 file, which the mentor approved instead of SolidWorks + sw2urdf. [Scripts on Windows](cad/README.md) export the CAD to `robotic_arm_description.zip`. [`cad_to_home.py`](src/fabri_arm_description/scripts/cad_to_home.py) then turns that into `fabri_arm_description`:
  - It moves every frame so that all joints at zero is the firmware's home pose (arm straight up). Each joint angle is then the servo angle minus a fixed offset.
  - It fixes the wrist joint names, which the export had swapped. The roll turns about the forearm and comes before the pitch.
  - It rebuilds the gripper's 4-bar linkage from the pin holes in the mesh. The real jaws turn at most 4° as they open. The model keeps them exactly parallel, because Gazebo's rigid contacts need flat pads to hold a cube.
- **Checked against the firmware:** a test runs the firmware's own inverse kinematics through the URDF. The link angles match exactly and the gripper points straight down. The CAD also shows two things the firmware model leaves out: the shoulder shaft sits 13.9 mm in front of the waist axis, and the forearm is 122.3 mm, not 120. Firmware targets land about 16 mm off on the CAD geometry.
- **Licence:** the design is Cults "Private use", so neither the CAD nor any mesh made from it is in this repo. [cad/README.md](cad/README.md) says where to get the CAD.

### The brief's steps

All done, including the optional extra:

1. Launch a pre-built arm (Panda) in Gazebo and RViz.
2. Teleoperate the joints: this arm in RViz with a slider per joint, and in Gazebo with servo-like controllers.
3. Command XYZ targets through MoveIt: first the Panda (`panda_move_to_xyz`), then this arm (`fabri_arm_moveit_config`). With 5 joints it can't reach arbitrary 6-D poses, so an analytic IK turns each point into a top-down joint goal.
4. Pick and place by detected colour.
5. Optional: find the bins from ArUco tags instead of fixed positions.

## Usage

### View the arm

Inside the container:

```bash
cd ~/ws && colcon build --packages-select fabri_arm_description
ros2 launch fabri_arm_description display.launch.py
```

RViz opens with a slider window for each joint. All sliders at zero is the firmware's home pose, with the arm straight up. The gripper slider opens the jaws from 0 (closed) to 0.72 rad (about 37 mm apart).

### Move the Panda

The Panda's MoveIt demo covers part of the brief's first and third steps. Inside the container:

```bash
ros2 launch moveit_resources_panda_moveit_config demo.launch.py
```

In RViz, add the **MotionPlanning** display if it is missing (Add → moveit_ros_visualization → MotionPlanning), drag the goal marker and click **Plan & Execute**. To send the gripper to an XYZ target instead, run this in a second shell:

```bash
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
- It picks a 25 mm cube off the ground, gripped the way `sort_cubes.py` grips, and holds it 6 cm up, nearly flat (the check allows 5° of tilt). This check is flaky: it passed 8 runs in 10, and in a failed run the cube can tip over or slide down the jaws.

### How the sorter works

The sort world has a red, a green and a blue 25 mm cube at irregular spots in reach, an open-topped bin of each colour, and a camera 0.8 m up (drawn in Gazebo, but too close to its own lens to see itself). ArUco tags lie flat on the table. Each bin has one beside it, whose ID gives the bin's colour (10 red, 11 green, 12 blue) and whose corners give its position and heading. Two anchor tags (0 and 1) lie at measured spots, and their 8 corners give the camera's pose through `solvePnP`. Neither the bins nor the camera has a hardcoded position, so a real webcam doesn't have to be mounted exactly. ArUco rather than QR because of the resolution: from 0.8 m a pixel is about 1.4 mm, so a 40 mm QR code gets 1.4 px per module and can't be read, while a 4×4 ArUco tag gets 5 px per cell.

`sort_cubes.py` exits with an error if a bin is missing or out of reach. It then repeats the steps below until the camera sees no cube left. It also ends with an error if it can't reach a cube (it names it), if a bin holds a cube of another colour (it never drops a cube into that bin) or if cubes are still left after six cycles.
1. It goes home and takes an image. The first image also gives the camera's pose and the bins. OpenCV thresholds each colour in HSV, blanks out the bin of that colour (so a cube already in its bin is ignored, but one dropped against its outside is still seen), and keeps blobs the size of a cube.
2. Each blob's centre, cast through the measured camera pose onto the plane half a cube up, gives the cube's position to within about 1 mm. Half a cube up, because away from the point under the camera the blob takes in the near side faces too, and a cube's outline is centred on the image of its centre. The bins come out within about 1 mm.
3. An analytic IK, the firmware's triangle on the real CAD geometry, turns each point into joint angles with the gripper pointing down. MoveIt plans each move around the ground, the bins and the cubes.
4. The arm picks the cube, with the held cube attached to the gripper in MoveIt so it clears the bin walls, and drops it in the bin of the **detected** colour. Nothing in the code says which cube goes where. The gripper's angle after closing shows whether the jaws stopped on a cube, and if they didn't, or the cube drops on the way, the arm looks again.

In the detections image, the part of the table the arm can't reach is darkened: every pixel, cast to a cube's centre height, goes through the same IK test as each cube.

## Wireless remote (real arm)

The real arm can be driven by a 2.4 GHz handheld remote (a 江协科技 kit: STM32F103C8T6, nRF24L01+ with a PA/LNA, two joysticks, 12 buttons, OLED). The remote's radio is nRF24, not Bluetooth, so it can't talk to the BlueBee on the arm's UART header. The arm gets its own nRF24L01 module, and the BlueBee stays for status messages. There are two firmwares:

- `firmware/arm/`: the arm's firmware from [my-first-robotic-arm](https://github.com/ThisNotDavid/my-first-robotic-arm), with the onboard joysticks replaced by the radio
- `firmware/rc/`: new firmware for the remote. It reads the sticks and buttons, sends a packet every 100 ms, and shows the link and stick values on the OLED.

Both use the same `radio.c`, with a radio address of their own, so another remote of this kit can't drive the arm. If you reuse this repo, change the 5 address bytes at the top of `radio.c` in both folders.

### Wiring the arm

An nRF24L01 module (the plain PCB-antenna one is enough) goes on the arm board's potentiometer header, which carries PA0–PA5, 3.3 V and GND:

| nRF24L01 | VCC | GND | CE | CSN | SCK | MOSI | MISO | IRQ |
|---|---|---|---|---|---|---|---|---|
| Blue Pill | 3.3 V | GND | PA0 | PA1 | PA2 | PA3 | PA4 | not connected |

Measure the header's 3.3 V pin before plugging the module in, because 5 V destroys it. Solder a 10–100 µF capacitor and a 100 nF capacitor across VCC and GND right at the module's pins. The servos share the board's supply, and an nRF24 drops packets or resets on a noisy supply. The remote needs no wiring.

### Setting up a project in STM32CubeIDE 2.1.1

CubeIDE 2.x no longer configures pins or generates code itself. That's done once in the standalone STM32CubeMX, and CubeIDE then builds and flashes. Do this once for each board: `roboticArm.ioc` from `firmware/arm/` and `remote.ioc` from `firmware/rc/`.

1. Make a folder for the project in your CubeIDE workspace, named like the `.ioc` (`roboticArm` or `remote`), and copy the `.ioc` into it. Generating inside this repo would fill it with ST's driver files.
2. Open that `.ioc` in STM32CubeMX. If it offers to download the STM32F1 firmware package (V1.8.7), accept. The pins, clocks and peripherals are already set. In **Project Manager**, check that the toolchain is **STM32CubeIDE**, then click **Generate Code**.
3. Copy the `.c` files from the repo folder into the project's `Core/Src` and the `.h` files into `Core/Inc`, replacing `main.c` and `main.h`.
4. Click **Generate Code** in CubeMX once more. CubeMX keeps everything between `USER CODE BEGIN` and `USER CODE END`, so this only brings the generated parts in line with your copy of CubeMX.
5. In CubeIDE: **File → Import → General → Existing Projects into Workspace**, select the project folder, then **Finish**.
6. Build with the hammer icon. Both should build with no errors. At the default Debug settings, the arm uses about 30 KB of the 64 KB flash and the remote about 14 KB.
7. Connect the ST-Link, then **Run → Run As → STM32 C/C++ Application**. Accept the default debug configuration (ST-LINK GDB server, SWD).

Connect the ST-Link to the remote's 4-pin SWD header (H1) as in the kit's `00-接线图/遥控器接线图.jpg`: GND, SWCLK, SWDIO, 3V3. If the remote is switched on from its battery, leave the ST-Link's 3.3 V wire off. Flashing replaces the remote's original firmware, and the kit's Keil projects are the way back.

If a menu in CubeIDE or CubeMX doesn't match these steps, note what you see instead and adjust. Only the generated parts depend on the tool version, and our files don't.

### Controls

| Remote | Arm |
|---|---|
| left stick, sideways | target x |
| left stick, up and down | target y |
| right stick, up and down | target z |
| right stick, sideways | gripper |
| K1 | target back home, straight up |

The sticks move the target at up to 6 cm/s, and the gripper at up to 60°/s. If no packet arrives for 300 ms, the target stops where it is. The remote's OLED shows `SIG` from 0 to 10, the number of its last 10 packets the arm acknowledged, and the four stick values from −100 to +100.

### Checks

`tests/firmware_test.sh` runs on the host in under a second. It checks the radio driver against a simulated nRF24 on the five pins (receive, send with and without an ack, brown-out recovery, matching settings on both ends), the arm's stick, home and link-loss logic, its serial command parser, the remote's stick scaling, buttons, packet and text, and the OLED font pixel by pixel. On the bench:
1. **Remote first:** switch it on. The OLED shows `SIG 0` (no arm yet), and the stick values follow the sticks, near 0 at rest.
2. **Supply:** with the arm's servos moving, scope VCC at the module's pins with a short ground spring. Expect less than about 100 mV peak to peak.
3. **SPI:** on a logic analyser (arm PA1–PA4), a read of register `RF_CH` shows MOSI 0x05 then 0xFF, and MISO the status byte then 0x02.
4. **Link:** with the arm on, the remote shows `SIG 10`. Switch the arm off and it falls to `SIG 0` within a second. CubeIDE's Live Expressions show each packet the arm receives in `radio_pkt`.
5. **Directions:** each stick moves one axis. If an axis runs backwards, swap its sign in `remote_task()` (`firmware/arm/joystick.c`).
6. **Link loss:** hold a stick and switch the remote off. The arm stops within about 300 ms.
7. **Everything else:** the calibration sweep (PB12 button) and the BlueBee's start-up messages still work.

## Real arm from ROS 2

The real arm can repeat the Gazebo sort. `sort_cubes.py` runs in the sim as usual, and `real_arm.py` sends the sim's joint angles to the real arm over the BlueBee 20 times a second. The colour decisions come from the sim's camera, and the real arm copies the motion with real cubes placed where the sim's cubes are.

Each update is one text line of six servo angles in tenths of a degree, servos 0 to 5 (base, shoulder, elbow, wrist roll, wrist pitch, gripper), for example `900 900 450 900 900 0`. The arm ignores any line that isn't exactly six numbers from 0 to 1800. It moves each servo towards the last line at up to 100°/s, starting from the angles it was outputting, so a big jump, a typo or a resumed link can't slam it. After the first good line it ignores the remote until reset. If the link drops, it finishes the move and holds.

Positions below are in mm from the waist axis. x is where the arm faces with the base servo at 90°, y is to the arm's left. "Left" is as seen standing behind the arm, facing where it faces.

### 0. Kit and safety

- **Tools:** calipers, a phone inclinometer app (or a small spirit level and set square), masking tape, a pencil, a logic analyser or scope for fault-finding, and a current readout on the servo supply (bench supply or USB meter) if you have one.
- **Cubes:** red, green and blue, 40 mm wide. The jaws can't grip 20 mm. Height 25–40 mm is fine, because only the width matters to the jaws. The sim keeps its 25 mm cubes.
- **Bins:** open boxes 70–85 mm across with walls 30 mm or lower. The real cube is gripped 12.5 mm above its bottom like the sim's, so its bottom follows the path MoveIt planned to clear the sim's 30 mm walls.
- **Emergency stop:** the servo power switch or plug. Keep a hand on it for every first move. The Blue Pill's reset is not an emergency stop: `Servo_Init()` snaps every servo to its start angle.
- Clear 30 cm around the arm.

### 1. Flash the firmware

1. In your CubeIDE `roboticArm` project (see [Setting up a project](#setting-up-a-project-in-stm32cubeide-211)), copy `link.c`, `main.c` and `servo.c` from `firmware/arm/` into `Core/Src`, and `link.h` and `servo.h` into `Core/Inc`. The `.ioc` hasn't changed, so there's nothing to regenerate.
2. Select the project and press F5 (Refresh) so CubeIDE sees `link.c`.
3. Build: 0 errors, 0 warnings.
4. Flash: **Run → Run As → STM32 C/C++ Application**.
5. Check the remote still drives the arm. Serial control only starts with the first line.

### 2. Pair and bind the BlueBee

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

### 3. Open the link (terminal A)

```bash
cat /dev/rfcomm0
```

Leave it running. It holds the Bluetooth connection open, so every later write reuses it instead of reconnecting, and it shows the arm's messages. Press the Blue Pill's reset: `Getting ready...` appears, then 5 s later `Done. Remote control enabled.` That proves the pairing, the baud rate and the arm-to-laptop direction. After that the arm reports its servo angles 20 times a second (`S 900 900 450 900 900 0`, see step 12) until the first line from the laptop. If the arm's power is cycled, the BlueBee loses power and `cat` ends, so start it again.

### 4. Helpers (terminal B)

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

### 5. Take over and check directions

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

### 6. Gripper

1. At home, step the last number from 0 towards 1800 in steps of 50 (5°). At each step, measure the gap between the jaw tips with calipers.
2. Write the table down (angle, gap) and keep it in `docs/`. It's what the sim gripper will be refitted to later.
3. When the gap stops changing or the servo buzzes, the jaws are at a stop. Go back 5° and no further on that side.
4. `GRIP_OPEN` is the angle with a gap of at least 50 mm, or the widest before the stop.
5. `GRIP_CLOSED`: hold a 40 mm cube centred between the jaws and close 2° (20) at a time until it holds against a gentle tug, then one step more. Then check three things:
   - The servo doesn't buzz continuously.
   - The current while holding is under half the gripper servo's stall current from its datasheet.
   - With no cube at all, the jaws at `GRIP_CLOSED` aren't against their stop. The sim starts with its jaws closed, so an empty gripper must not stall at this angle.
6. Put both angles, in degrees, at the top of `src/fabri_arm_description/scripts/real_arm.py`.

### 7. Trims

Servo angles step in 1.8° (20 in a line), so step one tick at a time and look for the tick nearest true. You never need to work out a sign:

1. **Shoulder:** inclinometer on the upper arm's flat side. Step the second number until the upper arm is vertical. Trim = (value − 900) / 10.
2. **Elbow:** shoulder at its new value. Step the third number until the forearm is vertical. Trim = (value − 450) / 10.
3. **Wrist pitch:** step the fifth number until the gripper body is vertical. Trim = (value − 900) / 10.
4. **Wrist roll:** step the fourth number until the jaws close left and right, across the arm's reach. Trim = (value − 900) / 10.
5. Leave the base at 0, because step 8 lays the table out around wherever the arm actually points.
6. Put the trims, in degrees, in `TRIM` in `real_arm.py`. `at` and the bridge run from the source file, so they apply at once.

### 8. Place the cubes with the arm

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

### 9. Place the bins by dropping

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

### 10. Dry run, then the real run

```bash
ros2 launch fabri_arm_description sim.launch.py world:=sort                          # container shell 1
ros2 launch fabri_arm_moveit_config move_group.launch.py                             # container shell 2
docker/exec.sh python3 -B src/fabri_arm_description/scripts/real_arm.py > /dev/rfcomm0  # terminal B
ros2 run fabri_arm_description sort_cubes.py                                         # container shell 3
```

When the bridge starts, the arm moves to the sim's pose (home, jaws at `GRIP_CLOSED`). Do the first run with no real cubes and watch every move: the jaw tips clear the table, the swings clear the bin walls, and the arm doesn't fall behind the sim. Then restart the sim (its sorted cubes stay in their bins), put the real cubes on their tape and run again.

### 11. Drive it by hand from RViz

The same chain without the sorter: you set each goal in RViz, Gazebo moves, and the real arm copies Gazebo. With the link open in terminal A (steps 2 and 3):

```bash
ros2 launch fabri_arm_description sim.launch.py                                          # container shell 1
ros2 launch fabri_arm_moveit_config move_group.launch.py                                 # container shell 2
ros2 service call /apply_planning_scene moveit_msgs/srv/ApplyPlanningScene "{scene: {is_diff: true, world: {collision_objects: [{id: ground, header: {frame_id: world}, primitives: [{type: 1, dimensions: [2.0, 2.0, 0.02]}], primitive_poses: [{position: {z: -0.011}, orientation: {w: 1.0}}], operation: 0}]}}}"  # container shell 3, once
docker/exec.sh python3 -B src/fabri_arm_description/scripts/real_arm.py > /dev/rfcomm0  # terminal B
```

The service call puts the table into MoveIt's planning scene, which otherwise only the sorter does. Without it MoveIt can plan through the table. Gazebo's ground would stop the sim arm, but the real arm would push into the real table at full torque. Run it again whenever you restart `move_group`.

When the bridge starts, the arm moves to the sim's pose (home, jaws at `GRIP_CLOSED`). Keep a hand on the servo power switch for the first moves. Then, in RViz's **MotionPlanning** panel:

- **Arm:** Planning Group `arm`. Drag the ball of the goal marker (the IK only sets position), set angles in the **Joints** tab, or choose Goal State `home`. Click **Plan**, check the preview clears the table, then **Execute**.
- **Gripper:** Planning Group `gripper`, Goal State `open` or `closed`, then Plan and Execute. The real gripper only ever goes to `GRIP_OPEN` or `GRIP_CLOSED`, switching at 0.6 rad.

Moves run at Velocity Scaling 0.1 in the panel, 29°/s per joint at most. Keep it at 0.3 or below: above 0.35 a joint can outrun the firmware's 100°/s per servo, and the real arm falls behind Gazebo.

### 12. Watch the remote in Gazebo and RViz

The other way round: the remote drives the real arm as usual, and Gazebo and RViz copy it. Until its first line from the laptop, the arm sends its six servo angles over the BlueBee 20 times a second, as `S` and six numbers in tenths of a degree, for example `S 900 900 450 900 900 0`. `real_arm.py listen` turns each one into joint goals for the sim's controllers. With the BlueBee bound (step 2):

```bash
ros2 launch fabri_arm_description sim.launch.py                                                      # container shell 1
ros2 launch fabri_arm_moveit_config move_group.launch.py                                             # container shell 2, for RViz
cat /dev/rfcomm0 | docker/exec.sh python3 -B src/fabri_arm_description/scripts/real_arm.py listen   # terminal A
```

The pipe replaces step 3's `cat`, so stop that one first: two readers split the bytes between them. Reset the arm. The boot text appears in terminal A as log lines, then Gazebo and RViz follow the sticks about 0.1 s behind.

- The sim arm is still a physical model. If it meets the ground or a cube in Gazebo, it stops there while the real arm carries on.
- `listen` takes the trims off, so the sim matches the real arm better once step 7 is done. The angles step in 1.8° and read up to 0.9° high, because the firmware reads them back from the timers with half a tick added.
- The sim gripper's opening is mapped linearly from `GRIP_CLOSED`–`GRIP_OPEN` onto its 0–37 mm stroke, so it only roughly matches until the gripper is refitted to step 6's table.
- The reports stop at the first line from the laptop (step 5, or the bridge in steps 10 and 11). A reset gives the arm back to the remote and starts them again.

### 13. Record a fallback

The sim's lift fails about one run in ten, and the real arm repeats any retry. Before starting `sort_cubes.py`, record from another container shell with `ros2 bag record -o ~/ws/log/demo_run /joint_states`, and stop it with Ctrl-C after the sort (`log/` is git-ignored). To replay a clean run, stop the sim and `move_group` so nothing else publishes `/joint_states`, start the bridge, then `ros2 bag play ~/ws/log/demo_run`.

### 14. Demo day

1. Power the arm. Run `rfcomm bind`, `stty`, then `cat` in terminal A. Reset the arm and check the boot text.
2. Cubes on their tape, bins in place.
3. Start the sim and `move_group`, then the bridge.
4. Run the sorter, or play the bag.
5. Afterwards: Ctrl-C the bridge (the arm holds), then reset the arm to hand it back to the remote.

### 15. Fault finding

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

### Limits

- The arm runs open loop, with no feedback.
- The colour decisions come from the sim's camera.
- Servo angles step in 1.8°. The fix is TIM1 and TIM4 at prescaler 72−1 and period 20000−1 (1 µs ticks) with `pulse_us_to_ticks()` returning microseconds, regenerated in CubeMX.
- After the first line, the remote is ignored until reset.

## Weekly progress

See [docs/weekly-progress.md](docs/weekly-progress.md).
