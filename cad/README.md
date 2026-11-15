# Arm CAD

The arm is the open-source design "Brazo robótico Arduino DIY con control de smartphone 2023" from Cults3D:
https://cults3d.com/en/3d-model/gadget/brazo-robotico-arduino-diy-con-control-de-smartphone-2023

Its licence is Cults "Private use", so the CAD file is not in this repo. Download the Fusion 360 file from Cults3D and save it here as `cad/fabri-creator-4.0-arm.f3d`. Git ignores it.

To turn it into meshes for the URDF, follow [src/fabri_arm_description/meshes/README.md](../src/fabri_arm_description/meshes/README.md).

A physical build of this arm, with STM32 firmware and inverse-kinematics joystick control: https://github.com/ThisNotDavid/my-first-robotic-arm
