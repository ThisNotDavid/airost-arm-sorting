# Arm CAD

The arm is the open-source design "Brazo robótico Arduino DIY con control de smartphone 2023" from Cults3D:
https://cults3d.com/en/3d-model/gadget/brazo-robotico-arduino-diy-con-control-de-smartphone-2023

Its licence is Cults "Private use", so the CAD file is not in this repo. Download the Fusion 360 file from Cults3D and save it here as `cad/fabri-creator-4.0-arm.f3d`. Git ignores it.

The URDF and its meshes are generated from this file in two stages. On Windows, the scripts in [fusion_scripts/](fusion_scripts/) export it from Fusion 360 to `robotic_arm_description.zip`. Then `src/fabri_arm_description/scripts/cad_to_home.py` converts that zip in the container ([src/fabri_arm_description/meshes/README.md](../src/fabri_arm_description/meshes/README.md) has those steps).

## Fusion 360 to robotic_arm_description.zip (Windows)

The scripts expect this layout under `C:\airost`:

- `fusion_scripts\`: this repo's `cad/fusion_scripts/`
- `fusion360-urdf-ros2-main\fusion360-urdf-ros2-main\`: [fusion360-urdf-ros2](https://github.com/runtimerobotics/fusion360-urdf-ros2) (MIT), downloaded as a zip and extracted there. Only its `Fusion_URDF_Exporter_ROS2/package/` skeleton is used (`setup.py`, RViz configs, lint tests).

1. Open the `.f3d` in Fusion 360 and run `URDF_Inspect` and `URDF_Export_Parts` (Utilities › Add-Ins › Scripts and Add-Ins, add each folder with +). Neither changes the design. They write `C:\airost\fusion_export\inspect_report.json` (occurrences and joints) and `C:\airost\fusion_export\parts\` (one STL per part, plus `parts.json` with mass properties).
2. In `C:\airost\fusion_scripts`, run `python -I build_ros2_package.py` (needs numpy and scipy). It groups the parts into links as `link_map.json` says, which also sets the joint names, limits and mass overrides, and writes `C:\airost\ros2_ws\src\robotic_arm_description\`.
3. `python verify_package.py` checks that package offline and renders a few poses to `C:\airost\fusion_export\renders\`.
4. Zip the `robotic_arm_description` folder itself (the zip must hold the folder, not just its contents) as `robotic_arm_description.zip` and save it in the repo root. Git ignores it.

A physical build of this arm, with STM32 firmware and inverse-kinematics joystick control: https://github.com/ThisNotDavid/my-first-robotic-arm
