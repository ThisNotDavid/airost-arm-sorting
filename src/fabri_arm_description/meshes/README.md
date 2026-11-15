# Arm meshes

The STL files for the arm go in this folder. Git ignores them because the CAD's Cults "Private use" licence doesn't allow publishing anything made from it. Without them, `display.launch.py` draws the arm with boxes and a cylinder, and those also serve as the collision shapes.

## Where they come from

`build_ros2_package.py` on the Windows machine exports them from `cad/fabri-creator-4.0-arm.f3d` into `robotic_arm_description.zip`. Save the zip in the repo root (git ignores it too), then from the repo root:

```bash
unzip -j -o robotic_arm_description.zip 'robotic_arm_description/meshes/*.stl' -d src/fabri_arm_description/meshes/
colcon build --packages-select fabri_arm_description   # inside the container, meshes are installed, not linked
```

There are two files per link. `<link>.stl` is the visual and `<link>_collision.stl` is a simplified hull for collisions.

## After regenerating the zip

The STLs keep the CAD's pose and frames, and `urdf/arm.urdf.xacro` turns them into the home pose. If the zip changes (different link grouping, a new CAD pose, changed joints), rebuild the generated block of the xacro inside the container, then rerun the tests:

```bash
cd ~/ws
python3 src/fabri_arm_description/scripts/cad_to_home.py robotic_arm_description.zip src/fabri_arm_description/urdf/arm.urdf.xacro
colcon build --packages-select fabri_arm_description
colcon test --packages-select fabri_arm_description && colcon test-result --verbose
```
