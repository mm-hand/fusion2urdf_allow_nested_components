# Autodesk Fusion 360 to URDF

This Fusion 360 add-in exports a robot model as a plain URDF file with assembly-positioned STL visual meshes, simple primitive collision geometry, and debug files. It does not generate xacro, Gazebo files, ROS 2 launch files, or a ROS 2 package.

## Installation

Here are the steps to install the script in Fusion 360

* **Step 1**: Download and <a href="https://www.autodesk.com/in/education/edu-software/fusion" target="_blank">install Autodesk Fusion 360 in your computer</a>

* **Step 2**: Download repository as Zip file and extract the file to a location.

* **Step 3**: Open Fusion 360, and press *Shift+S*, this will show the Scripts and Add-Ins like shown below

<p align="center">
  <img src="img/scripts_ui.png" alt="Scripts and Add-Ins UI">
</p>

Click on the *Green +* icon and choose Script or add-in from device. This will show a an open file dialog option to select the extracted script folder as shown below. 
The folder we have to browse is *Fusion_URDF_Exporter_ROS2*. 

<p align="center">
  <img src="img/script_location.png" alt="Script Location">
</p>

After selecting the folder, it will show the new script as *Fusion_URDF_Exporter_ROS2* under *My Scripts*.

* **Step 4**: Press Shift+S to see the *Scripts and Add-Ins Window* (Utilities -> ADD-INS)

<p align="center">
  <img src="img/fusion360_script.png" alt="Fusion 360 Script Location">
</p>

The installation is successfull if you are seeing the script under *My Scripts*.

After installing the script, let's dive into some important design practices we have to do to make the script work.

## Export Workflow

1. Open the Fusion 360 design you want to export.
2. Press *Shift+S* to open *Scripts and Add-Ins*.
3. Select and run *Fusion_URDF_Exporter_ROS2*.
4. Choose an export folder when prompted.
5. The exporter creates `<robot_name>_description` in the selected folder and writes the result there. If you select an existing folder with that exact name, the exporter writes into it directly.

The output folder contains:

```text
urdf/<robot_name>.urdf
meshes/<link_name>.stl
debug_export_graph.txt
debug_joint_origin_candidates.csv
debug_joint_origin_trace.txt
debug_collision_primitives.csv
```

If the export fails with a Python exception, the exporter also writes:

```text
export_error_traceback.txt
```

The generated URDF uses relative visual mesh paths such as `../meshes/base_link.stl`, so the `urdf/` and `meshes/` folders should stay together. Collision elements use simple URDF primitives for sphere-, cylinder-, and capsule-like parts; other parts reuse the visual mesh as their collision mesh. You can load the URDF with any standard URDF viewer, RViz setup, simulator, or downstream conversion tool that accepts plain URDF.

## Fusion Design Requirements

Use the right-hand rule for the model coordinate system. A common convention is:

1. `+X`: robot forward direction.
2. `+Y`: robot left direction.
3. `+Z`: robot upward direction.

The design must contain a link named `base_link`. This is the root link of the exported URDF and should be aligned with the Fusion root coordinate system. Other links are named from their Fusion occurrence paths so repeated component instances remain unique.

Model each moving robot link as a Fusion occurrence with direct bodies:

- Occurrences with direct bodies are exported as links with STL meshes.
- Empty occurrences are not exported as URDF links.
- Nested subcomponents are allowed. Only geometry-bearing occurrences become links; empty assembly folders are skipped.
- If a Fusion joint references an empty occurrence, that occurrence must contain exactly one geometry-bearing descendant so the exporter can resolve it unambiguously.

Fusion joints should follow this convention:

- `Component1` is the child link.
- `Component2` is the parent link.
- Supported joint types are Rigid, Revolute, and Slider.
- Each non-root URDF link must have exactly one parent in the final tree.

The exporter uses Fusion joint frame transforms to compute URDF joint origins and axes. Link frames are kept aligned with `base_link`, while STL visual meshes are exported in their assembly positions and offset back into each link frame from the URDF visual origin. Default collision geometry is fitted from those visual STL files as simple primitives. Avoid editing the generated URDF to compensate for CAD mistakes; instead, check the Fusion joint placement and rerun the export.

These cases are not handled automatically and may require manual URDF editing:

- Closed kinematic loops.
- Spherical or ball joints.
- Mechanisms where one link has multiple parents.
- Missing joint origins or ambiguous joint endpoints.
- Simulation-only parameters such as friction, transmissions, controllers, sensors, or Gazebo plugins.

## Examples

The repository still includes the original example files:

- [demos/rosbot/rosbot.f3d](demos/rosbot/rosbot.f3d)

## Collision Geometry

The default URDF already contains collision geometry. The exporter samples each
visual STL and writes simple primitives only for sphere-, cylinder-, or
capsule-like links. If a link does not match those simple shapes, the exporter
uses the original visual STL as the collision mesh for that link. Capsule-like
links along the same kinematic chain are smoothed so cylinders and their end
spheres share a clean axis.

For a more detailed collision model, run the optional CoACD post-processor
outside Fusion 360. It keeps the original visual meshes and creates a second URDF
whose collision elements reference convex decomposition STL files. Before CoACD
runs, the post-processor builds a coarse voxel envelope for each link so internal
holes and channels do not produce excessive collision detail.

Install its dependencies outside Fusion 360:

```powershell
python -m pip install -r requirements-postprocess.txt
```

Run it on an exported URDF:

```powershell
python tools/decompose_collision_meshes.py C:\path\robot_description\urdf\robot.urdf --max-convex-hulls 16
```

The default output is:

```text
urdf/<robot>_collision_coacd.urdf
meshes/collision_coacd/<link>_<index>.stl
debug_collision_coacd.csv
```

By default the CoACD tool limits each link to 16 convex hulls to keep runtime and
simulator load bounded. Use `--envelope-voxel-count` and
`--envelope-close-iterations` to tune the envelope resolution and hole-closing
strength. Use `--max-convex-hulls -1` only when you want an unbounded high-detail
decomposition and are prepared for longer processing time.

## License

MM-Hand licensing terms (software, hardware files, documentation, and how to request a commercial license) are in [LICENSING.md](LICENSING.md).

This repository also contains a Fusion 360 add-in derived from *fusion2urdf* by Lentin Joseph. That upstream code remains under the MIT License (© 2024 Lentin Joseph, see [LICENSE](LICENSE)); the MM-Hand guide does not replace it.
