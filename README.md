# RoboForge Studio

AI-assisted parametric CAD for robots. Give it a **photo, sketch or description** and it builds a real
3D CAD model (OpenCascade B-rep solids) with links, joints, motors, sensors and CAD-accurate mass
properties. You then edit it in a browser CAD editor, check it in MuJoCo, and export a simulation-ready
**URDF, SDF (Gazebo Sim), MJCF (MuJoCo)** and **STEP** package.

![The RoboForge editor playing a joint-sweep simulation of the SCARA template](https://raw.githubusercontent.com/imdsafi09/roboforge/main/docs/motion/app.webp)

## Robots in motion

The built-in templates, simulated in MuJoCo with gravity, contacts and their own motor limits, and drawn in the
RoboForge viewer. The motions come from [`examples/motions.py`](https://github.com/imdsafi09/roboforge/blob/main/examples/motions.py),
which you can run and change. They are simple scripted movements without balance control.

<table>
<tr>
<td align="center"><img src="https://raw.githubusercontent.com/imdsafi09/roboforge/main/docs/motion/arm.webp" width="380" alt="Industrial arm, pick-and-place path (animation)"><br>Industrial arm, pick-and-place path</td>
<td align="center"><img src="https://raw.githubusercontent.com/imdsafi09/roboforge/main/docs/motion/servo_arm.webp" width="380" alt="Desktop servo arm, pick-and-place path (animation)"><br>Desktop servo arm, pick-and-place path</td>
</tr>
<tr>
<td align="center"><img src="https://raw.githubusercontent.com/imdsafi09/roboforge/main/docs/motion/scara.webp" width="380" alt="SCARA, pick-and-place path (animation)"><br>SCARA, pick-and-place path</td>
<td align="center"><img src="https://raw.githubusercontent.com/imdsafi09/roboforge/main/docs/motion/gantry.webp" width="380" alt="Cartesian gantry, pick-and-place path (animation)"><br>Cartesian gantry, pick-and-place path</td>
</tr>
<tr>
<td align="center"><img src="https://raw.githubusercontent.com/imdsafi09/roboforge/main/docs/motion/quadruped.webp" width="380" alt="Quadruped, trotting (animation)"><br>Quadruped, trotting</td>
<td align="center"><img src="https://raw.githubusercontent.com/imdsafi09/roboforge/main/docs/motion/hexapod.webp" width="380" alt="Hexapod, walking on three legs at a time (animation)"><br>Hexapod, walking on three legs at a time</td>
</tr>
<tr>
<td align="center"><img src="https://raw.githubusercontent.com/imdsafi09/roboforge/main/docs/motion/humanoid.webp" width="380" alt="Humanoid, squatting (animation)"><br>Humanoid, squatting</td>
<td align="center"><img src="https://raw.githubusercontent.com/imdsafi09/roboforge/main/docs/motion/diff_drive.webp" width="380" alt="Differential drive, S-curve (animation)"><br>Differential drive, S-curve</td>
</tr>
</table>

## Built-in robot templates

Pick one in the **Templates** tab, set its size and options, and edit it from there.

<table>
<tr>
<td align="center"><img src="https://raw.githubusercontent.com/imdsafi09/roboforge/main/docs/robots/arm.jpg" width="270" alt="Industrial arm"><br><b>Industrial arm</b><br>3-7 joints, optional gripper</td>
<td align="center"><img src="https://raw.githubusercontent.com/imdsafi09/roboforge/main/docs/robots/servo_arm.jpg" width="270" alt="Desktop servo arm"><br><b>Desktop servo arm</b><br>hobby servos, printed parts</td>
<td align="center"><img src="https://raw.githubusercontent.com/imdsafi09/roboforge/main/docs/robots/scara.jpg" width="270" alt="SCARA"><br><b>SCARA</b><br>two joints and a Z shaft</td>
</tr>
<tr>
<td align="center"><img src="https://raw.githubusercontent.com/imdsafi09/roboforge/main/docs/robots/gantry.jpg" width="270" alt="Cartesian gantry"><br><b>Cartesian gantry</b><br>X, Y and Z axes</td>
<td align="center"><img src="https://raw.githubusercontent.com/imdsafi09/roboforge/main/docs/robots/diff_drive.jpg" width="270" alt="Differential-drive robot"><br><b>Differential-drive robot</b><br>LiDAR and camera</td>
<td align="center"><img src="https://raw.githubusercontent.com/imdsafi09/roboforge/main/docs/robots/mecanum.jpg" width="270" alt="Mecanum platform"><br><b>Mecanum platform</b><br>four mecanum wheels</td>
</tr>
<tr>
<td align="center"><img src="https://raw.githubusercontent.com/imdsafi09/roboforge/main/docs/robots/tracked_rover.jpg" width="270" alt="Tracked rover"><br><b>Tracked rover</b><br>two tracks</td>
<td align="center"><img src="https://raw.githubusercontent.com/imdsafi09/roboforge/main/docs/robots/quadruped.jpg" width="270" alt="Quadruped"><br><b>Quadruped</b><br>12 joints</td>
<td align="center"><img src="https://raw.githubusercontent.com/imdsafi09/roboforge/main/docs/robots/hexapod.jpg" width="270" alt="Hexapod"><br><b>Hexapod</b><br>18 joints</td>
</tr>
<tr>
<td align="center"><img src="https://raw.githubusercontent.com/imdsafi09/roboforge/main/docs/robots/humanoid.jpg" width="270" alt="Humanoid"><br><b>Humanoid</b><br>20 joints</td>
<td align="center"><img src="https://raw.githubusercontent.com/imdsafi09/roboforge/main/docs/robots/quadcopter.jpg" width="270" alt="Quadcopter drone"><br><b>Quadcopter drone</b><br>four propellers</td>
<td align="center"><img src="https://raw.githubusercontent.com/imdsafi09/roboforge/main/docs/robots/pan_tilt.jpg" width="270" alt="Pan-tilt camera"><br><b>Pan-tilt camera</b><br>two servos</td>
</tr>
<tr>
<td align="center"><img src="https://raw.githubusercontent.com/imdsafi09/roboforge/main/docs/robots/gripper.jpg" width="270" alt="Parallel gripper"><br><b>Parallel gripper</b><br>two mirrored fingers</td>
</tr>
</table>

## What it does

| Area | Details |
|---|---|
| **AI creation** | Photo(s) and/or text → full robot model via Claude (vision + reasoning). "Modify current" edits the open model from an instruction ("make the forearm 100 mm longer and add a wrist camera"). Output is validated against the part catalog and automatically repaired. Without credentials an offline parser maps descriptions onto parametric templates. |
| **CAD kernel** | OpenCascade through CadQuery: booleans, fillets, chamfers, shells, hole patterns, involute gears, polar/linear arrays. Mass, centre of mass and full inertia tensors come from the B-rep solids, not bounding boxes. |
| **Part library** | 45+ parametric parts: primitives; plates, T-slot extrusions (2020–4080), link bars, L/U brackets, tubes, bent frames, enclosures; involute spur gears, racks, GT2 pulleys, shafts, bearings, couplings, lead screws, linear rails and carriages; hobby and Dynamixel servos, DC gear motors, BLDC outrunners, NEMA steppers, robot joint actuators, linear actuators; wheels, mecanum and omni wheels, ball casters, tracks, propellers, feet; gripper fingers, suction cups; PCBs, batteries, LiDARs, cameras; custom extrusions and revolves. |
| **Templates** | Industrial 3–7-DOF arms with gripper, desktop servo arm, SCARA, Cartesian gantry, differential drive, mecanum, tracked rover, quadruped, hexapod, humanoid, quadcopter, pan-tilt head, parallel gripper. |
| **Editor** | Three.js viewport (shaded, edges, wireframe, X-ray), click to select, move/rotate gizmos with snapping, measure tool, model tree, parametric inspector for parts, links, joints and sensors, undo/redo, joint sliders, animation, reachable-workspace cloud, frames/joint-axes/COM/collision overlays, live URDF/SDF/MJCF code view. |
| **Physics check** | MuJoCo: compiles the model, finds the worst-case gravity torque per joint over random poses and compares it with the motor rating, checks self-collision at rest, checks stability over 3 s (tipping, joint sag), and plays back "hold" or "joint sweep" simulations in the editor. **Auto-size motors** sets effort limits from the worst-case load × safety factor, and from the torque needed to reach top speed in 0.25 s. |
| **Export** | A ROS 2 package `<name>_description`: URDF (with `ros2_control`, mimic joints, Gazebo sensor tags) + a relative-path URDF for PyBullet/Isaac Sim; SDF 1.9 model + world with joint controllers and sensors; MJCF with actuators, sensors, equality constraints and floor; per-part STL meshes; coloured STEP assembly (mm); GLB; STL; RViz and Gazebo launch files; controller YAML. |

## Status

Version 0.1, early. The editor, templates, part library, physics checks, exports and installers are covered by
automated tests. The Claude path (photo or text to model) is tested against a local stand-in for the API, not yet
judged on a set of real photos, so treat its results as a first draft.

## Install

Needs an internet connection the first time (about 400 MB of CAD and physics libraries). Nothing needs admin
rights, except missing system packages on Ubuntu.

**Windows 10/11:** [download the ZIP](https://github.com/imdsafi09/roboforge/archive/refs/heads/main.zip), unzip it
and double-click `install.cmd`. It finds Python 3.10-3.14 (or offers to install Python 3.12), then adds a Start Menu
and desktop shortcut and the `roboforge` command. Uninstall from Settings > Apps.

**Ubuntu 22.04 or newer:**

```
git clone https://github.com/imdsafi09/roboforge.git
cd roboforge
bash install.sh
```

This adds an app-menu entry and the `roboforge` command. Uninstall with
`bash ~/.local/share/roboforge/uninstall.sh`.

**With pip, in your own environment** (Python 3.10-3.14):

```
pip install roboforge-studio
roboforge serve
```

On a Linux machine without a desktop, the CAD kernel also needs `sudo apt install libgl1 libegl1 libxrender1`.

## Run

Open **RoboForge Studio** from the Start Menu or app menu, or run `roboforge serve`. The editor opens in your browser
at http://127.0.0.1:8765; it runs on your computer and is not visible to others. Close its window to stop it.

### Connect Claude (optional)

Creating models from photos, and editing them by instruction, uses the Claude API. Your prompts and photos are sent
to Anthropic, and usage is billed to your Claude Console account. Create an API key at https://platform.claude.com,
then:

```
roboforge set-key          # asks for the key; saved as plain text in your user folder
```

Restart RoboForge afterwards. `ANTHROPIC_API_KEY` or an `ant auth login` sign-in also work. `roboforge set-key --clear`
removes the key. Without Claude, everything else still works, and text descriptions are matched to the templates.

## Command line

```
roboforge template arm -o arm.json --param reach=0.9 --param payload=3
roboforge generate "warehouse AMR 800x600 mm with lidar" -o amr.json
roboforge generate --image robot.jpg "it is about 60 cm tall" -o robot.json
roboforge generate --edit arm.json "add a second camera on the base" -o arm2.json
roboforge check arm.json   # MuJoCo physics report, exit code 1 on errors
roboforge export arm.json -o out --zip
```

## Model format

Models are plain JSON in SI units (see `roboforge/spec.py`). Links hold parametric parts placed in the
link frame; joints follow URDF semantics (child frame = joint frame at zero). The same file opens in the
editor, the CLI, and is what the AI writes.

## Limits

* Photo input gives a **parametric reconstruction** from the catalog. It is not photogrammetry, so check
  critical dimensions.
* Kinematic trees only (URDF rule): closed loops such as delta robots or four-bar linkages need to be
  modelled as a tree plus mimic joints, or finished in the target simulator.
* Track and propeller physics are simplified (tracks ride on hidden wheels; propellers spin without thrust).

## Tests

```
pip install -e .[test]
pytest
```

## Licence

MIT. The bundled [three.js](https://threejs.org) files are also MIT (see their [licence](https://github.com/imdsafi09/roboforge/blob/main/roboforge/web/vendor/three/LICENSE)).
