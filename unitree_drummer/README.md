# Unitree drummer starter

Python starter for Ubuntu 24.04, ROS 2 Jazzy, and RViz2. Like the HW7 node, it calls an update function on a 100 Hz ROS timer and publishes joint states. At startup the model holds an approximate seated pose. The drum chart and both stick-tip frames are ready for the kinematics implementation.

## Build and run

Run from the project checkout containing `unitree_drummer`, `g1_description`, and `drum_kit/`:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to unitree_drummer
source install/setup.bash
ros2 launch unitree_drummer drummer.launch.py
```

The launch file opens RViz with the project's [viewurdfplus.rviz](../rviz/viewurdfplus.rviz). It uses `pelvis` as the fixed frame, shows the G1 and drum kit, and displays TF axes for the pelvis, stick tips, and drumheads. Stop older copies of the description publishers or close your previous demo launch before starting this one.

From another directory, pass absolute paths with `kit_urdf:=/path/to/drum_kit/drum_kit.urdf` and `rviz_config:=/path/to/rviz/viewurdfplus.rviz`. Use `kit_z:=...` to change the kit's vertical offset relative to the pelvis and `rviz:=false` to run without the GUI. Pass a custom chart with `chart:=/path/to/song.json`. The example chart is [test_groove.json](config/test_groove.json).

To play the drums live from your keyboard, launch with `keyboard:=true` and run `ros2 run unitree_drummer drum_keys` in a second terminal. See [KEYBOARD_UI.md](KEYBOARD_UI.md). Every hit also plays a drum sound (turn it off with `sound:=false`), and with `flash:=true` the robot flashes red in RViz when it can't reach a note.

**Stroke spline:** every stroke (approach, downstroke and recovery) is a cubic by default. Launch with `spline:=quintic` for a quintic, which also starts and stops with zero acceleration, so the joins between strokes are smoother. Its peak speed is about 25% higher for the same time, so on tight moves it reaches the joint speed limits sooner. The arm planner uses the same spline, so notes it can't fit are skipped as usual.

```bash
ros2 launch unitree_drummer drummer.launch.py spline:=quintic
```

**Videos without ROS:** [tools/render_video.py](../tools/render_video.py) renders an MP4 of any beat line, with drum sounds, using the node's own motion code. See [tools/README.md](../tools/README.md).

Songs are in [songs_sequencing.py](unitree_drummer/sequencing/songs_sequencing.py): *Runaway Baby* (164 BPM, the default `BEAT_LINE`), *Sweater Weather* (124 BPM, `SWEATER_WEATHER`), *Simple Man* (60 BPM, `SIMPLE_MAN`), *Nothing Else Matters* (6/8, `NOTHING_ELSE_MATTERS`), *Back in Black* (94 BPM, `BACK_IN_BLACK`; every eighth at 85 BPM, `BACK_IN_BLACK_FULL`), the *Whiplash* solo (330 BPM, simplified, `WHIPLASH`) and the "ba dum tss" sting (`BA_DUM_TSS`). To play one, set `BEAT_LINE` to it in [trajectory_node.py](unitree_drummer/utils_ros/trajectory_node.py). At its tempo, 17 of the solo's 60 notes are out of reach; those are skipped (and flash red with `flash:=true`).

The default kit uses an STL converted from the downloaded OBJ in [drum_kit](../drum_kit) so RViz can display the detailed geometry. The URDF supplies a single display color. The original OBJ, MTL, and textures are kept together for use in other viewers. The drumhead frames are initial estimates from the mesh and can be adjusted in [drum_kit.urdf](../drum_kit/drum_kit.urdf) after checking them in RViz.

## Where to code

Open [kinematics.py](unitree_drummer/kinematics.py). Build chains from `pelvis` to `left_drumstick_tip` and `right_drumstick_tip`. The actual URDF text and active joint names are passed into the class. Model waist joints as shared variables and keep both legs at the seated pose.

`DrummerKinematics.update(time_s, hits, previous)` receives time since song start, chart events, and the previous upper-body joint positions in radians. Return a mapping with every active joint. The placeholder returns the previous pose. Each chart event gives a time, a drumhead frame, and a priority. Events at the same time are simultaneous. Implement FK, target generation, and IK here. For a first pass, try one hit before coordinating both arms and applying the priority rule. See [Kinematics.md](../Kinematics.md) for the planned solver and tests.

The first chart hit has a two-second pre-roll after the joint-state publisher connects. To use TF in the solver, add a listener to the node or use the kit URDF and the launch offset to resolve the head frames. A sample, once the launch is running:

```bash
ros2 run tf2_ros tf2_echo pelvis left_drumstick_tip
ros2 run tf2_ros tf2_echo pelvis snare_head
```

This launch is for RViz visualization. Hit detection, audio playback, and hardware control are future implementation work.
