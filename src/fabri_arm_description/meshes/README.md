# Arm meshes

The STL files for the arm go in this folder. Git ignores them because the CAD's Cults "Private use" licence doesn't allow publishing anything made from it. Without them, the launch files draw the arm with boxes and a cylinder, and those also serve as the collision shapes.

## Where they come from

On Windows, the scripts in [cad/fusion_scripts/](../../../cad/fusion_scripts/) export the arm from `cad/fabri-creator-4.0-arm.f3d` into `robotic_arm_description.zip` ([cad/README.md](../../../cad/README.md) has those steps). Save the zip in the repo root (git ignores it too), then inside the container:

```bash
cd ~/ws
python3 src/fabri_arm_description/scripts/cad_to_home.py robotic_arm_description.zip
colcon build --packages-select fabri_arm_description   # meshes are installed, not linked
colcon test --packages-select fabri_arm_description && colcon test-result --verbose
```

The script rebuilds the generated block of `urdf/arm.urdf.xacro` and rewrites every STL here. Don't unzip the meshes by hand, because the script changes some of them.

## What the script does to them

- Most links get `<link>.stl` (visual) and `<link>_collision.stl` (the zip's simplified hull), unchanged. The xacro turns them into the home pose.
- `base_link_collision.stl` is the full visual mesh. The zip's simplified hull bridges the gaps between the legs, so cubes near the arm would rest on an invisible ramp.
- Each finger is split into three parts of the gripper's 4-bar linkage: `finger_*_link` (gear and crank), `finger_*_rocker_link` and `finger_*_jaw_link`. The split uses the pin holes found in the mesh. These parts collide as boxes. The jaws get a box pad over their gripping zone.
