# Keyboard Drum UI

Play the simulated G1 live: press a key in a terminal and the robot hits that drum in RViz. The robot picks which arm to use, moves the stick to hover over the drum, and strikes it.

## Quick start

You need two terminals. In both, source ROS and the workspace first:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

**1. Build.** Rebuild once after pulling, so the new `drum_keys` command is installed:

```bash
colcon build --symlink-install --packages-up-to unitree_drummer
```

**2. Terminal 1: start the simulation in keyboard mode.**

```bash
ros2 launch unitree_drummer drummer.launch.py keyboard:=true
```

RViz opens with the robot seated at the kit. Wait for this line in the log, which means the robot is ready:

```
Keyboard mode: waiting for keys from drum_keys.
```

**3. Terminal 2: start the keyboard UI.**

```bash
ros2 run unitree_drummer drum_keys
```

Keep this terminal focused and press keys. Press `q` to quit.

> The UI has to run in its own terminal with `ros2 run`. `ros2 launch` does not pass keyboard input to its nodes, so it can't be started from the launch file.

## Keys

| Key | Drum | Frame in `drum_kit.urdf` |
|---|---|---|
| `c` | Crash | `crash_head` |
| `h` | Hi-hat | `hi_hat_head` |
| `s` or `space` | Snare | `snare_head` |
| `t` | Tom 1 (left rack) | `left_rack_tom_head` |
| `y` | Tom 2 (right rack) | `right_rack_tom_head` |
| `f` | Floor tom | `floor_tom_head` |
| `r` | Ride | `ride_head` |
| `b` | Ba dum tss: snare, snare, crash | |
| `q` or `Esc` | Quit the UI | |

Upper and lower case both work. Other keys are ignored.

`b` plays the "ba dum tss" joke sting, counted "1-and-2": snare, snare, crash as eighth, eighth, quarter. The UI sends one `ba_dum_tss` command on `/drum_key`. The drummer schedules all three hits at once, 0.5 s apart (one eighth note at 60 BPM, `BA_DUM_TSS_PATTERN` in `songs_sequencing.py`), so the rhythm is exact. 60 BPM is the fastest tempo at which the crash can still be reached. To play it as a song instead, set `BEAT_LINE = BA_DUM_TSS` in `trajectory_node.py`.

## What the screen shows

```
Drum keyboard  -  press a key to hit that drum, q to quit

   c   Crash
   h   Hi-hat
   s   Snare
   ...

Robot listening: yes

History:
14:02:11  sent   snare_head
14:02:11  robot  snare_head -> left arm in 0.25s
```

- **Robot listening** shows `yes` once the drummer node is subscribed. If it shows `NO`, the simulation isn't running, or wasn't started with `keyboard:=true`.
- **History** shows the last 10 events:
  - `sent` is a key you pressed.
  - `robot` is the drummer node's reply. It says which arm will play and how long until the stick lands, or why the hit was refused.

## How a key press becomes a hit

1. The UI publishes the drum name, such as `snare_head`, on the `/drum_key` topic.
2. The drummer node chooses an arm: whichever stick tip is closest to the drum, with a penalty for crossing the arms. If an arm still has a hit queued, the node counts it as already at that drum. This is a quick geometric version of the song planner's cost in `choose_arm_sequencing.py`. The full simulated cost is too slow to run inside a key-press callback.
3. The node adds the hit to the same beat line that songs use and replies on `/drum_key_status`.
4. The usual motion runs:
   - **Approach** to the drum's hover point. It starts at the key press, or when the previous hit's recovery ends if that's later. Its length is based on the distance, at about 1.5 m/s.
   - **Downstroke**, 0.15 s.
   - **Recovery** back to hover, 0.20 s.

   Drum avoidance and torso/arm repulsion stay on, the same as when playing a song.

### Latency

How long a hit takes to land depends on how far the stick has to travel:

| Situation | Time from key press to strike |
|---|---|
| Same drum again (stick already hovering) | about 0.25 s |
| Neighboring drum | about 0.4–0.5 s |
| Across the kit (e.g. snare → crash) | about 0.6 s |

### Limits

- **One hit at a time.** Hits play one after another. Each takes at least 0.35 s (downstroke plus recovery), so the fastest rate is just under 3 hits per second. Pressing two keys together plays them in sequence, not as a chord.
- **Short queue.** A hit that would land more than 1.5 s after its key press is dropped, and the robot replies `busy: ... dropped (too many hits queued)`. That keeps the robot from lagging further and further behind when you type quickly.
- **What counts as a hit.** A stroke counts when the stick tip gets within 2 cm of the drum head's contact point at the beat time. A stroke that misses makes no sound and logs a warning (and flashes the robot red, if the flash is on).

## Red flash: notes the robot can't reach

With the flash turned on (see below), when the robot gives up on a note it flashes red in RViz for 0.4 s, with a red dot on the drum it couldn't reach. This happens when:

- the planner skips a song note because no arm can reach that drum in time (the flash comes at the note's beat time, and the log says `could not reach <drum> at <time>s`),
- a key press is dropped (`busy: ...`),
- a stroke misses its drum by more than 2 cm.

The flash is a red copy of the robot's meshes published as markers on `/drum_fail` (the **Fail Flash** display in `rviz/viewurdfplus.rviz`). If you use another RViz config, add a MarkerArray display on `/drum_fail`.

The flash is off by default. Turn it on at launch:

```bash
ros2 launch unitree_drummer drummer.launch.py flash:=true
```

or switch it on and off while the robot is playing:

```bash
ros2 param set /drummer flash true
```

```bash
ros2 param set /drummer flash false
```

The skipped notes and misses are still logged when the flash is off. You can also hide it in RViz by unticking the **Fail Flash** display.

## Sound

Every hit plays a drum sound, in keyboard mode and when playing songs. The `drum_sounds` node starts with the launch file and listens on `/drum_hit`. Turn it off with `sound:=false`:

```bash
ros2 launch unitree_drummer drummer.launch.py keyboard:=true sound:=false
```

- **Synthesized sounds:** there are no audio files. Each drum's sound is synthesized when the node starts: pitched, decaying tones for the snare and toms, and filtered noise plus metallic partials for the hi-hat, crash and ride. Each drum has its own sound.
- **Players:** the sounds play through the first player found: `paplay` (PulseAudio/PipeWire, standard on Ubuntu desktop), `aplay`, `afplay` (macOS) or `ffplay`. If none is installed, the node logs a warning and stays silent.
- **Accurate hits only:** a sound plays only when the stick really reaches the drum (see *What counts as a hit*), so what you hear matches what you see.
- **Timing:** sounds play at the moment of contact, so expect a few tens of milliseconds of delay from the audio player.

## Topics

| Topic | Type | Direction | Contents |
|---|---|---|---|
| `/drum_key` | `std_msgs/String` | UI → drummer | Drum frame name, e.g. `snare_head`, or `ba_dum_tss` |
| `/drum_hit` | `std_msgs/String` | drummer → drum_sounds | Drum frame name, published at the moment a stick reaches that drum |
| `/drum_fail` | `visualization_msgs/MarkerArray` | drummer → RViz | Red robot + drum markers (0.4 s lifetime) when a note is skipped, dropped or missed |
| `/drum_key_status` | `std_msgs/String` | drummer → UI | `snare_head -> left arm in 0.25s`, `busy: ...`, `not ready: ...`, or `unknown drum ...` |

Hits can be sent without the UI too, for example from a script or another terminal:

```bash
ros2 topic pub --once /drum_key std_msgs/msg/String "{data: crash_head}"
```

## Files

| File | What it does |
|---|---|
| `unitree_drummer/utils_ros/drum_keys_node.py` | The terminal UI (`curses`). The key map is the `KEYS` dictionary at the top. |
| `unitree_drummer/sequencing/live_hits_sequencing.py` | Arm choice and hit timing for live hits. Settings at the top: `APPROACH_SPEED`, `MIN_APPROACH_S`, `MAX_QUEUE_S`. |
| `unitree_drummer/utils_ros/trajectory_node.py` | The `keyboard` parameter, the `/drum_key` subscriber (`on_drum_key`), and the per-hit approach start in `scheduled_targets`. |
| `unitree_drummer/utils_ros/drum_sounds_node.py` | Drum sound synthesis (`synthesize`) and the node that plays a sound on each `/drum_hit`. |
| `unitree_drummer/utils_ros/fail_flash.py` | Builds the red flash markers from the robot description (`robot_flash_markers`, `fail_flash`). |
| `launch/drummer.launch.py` | The `flash:=true\|false` (default `false`), `keyboard:=true\|false` (default `false`) and `sound:=true\|false` (default `true`) launch arguments. |

With `keyboard:=false`, the default, nothing changes: the node plays `BEAT_LINE` as before.

## Changing the keys

Edit `KEYS` in `drum_keys_node.py`. Each entry maps a key to a drum frame and a label:

```python
KEYS = {
    'c': ('crash_head', 'Crash'),
    ...
}
```

The drum frame must be one of the names in `DRUM_TARGETS` (`sequencing/drum_targets_sequencing.py`). The drummer node refuses any other name with `unknown drum`. Rebuild after editing unless you built with `--symlink-install`.

## Troubleshooting

| Problem | Fix |
|---|---|
| `drum_keys needs a terminal` | Run the UI directly with `ros2 run`, not from a launch file or with its input redirected. |
| `Robot listening: NO` | Start terminal 1 with `keyboard:=true`, and check that both terminals sourced the same workspace. |
| Robot replies `not ready` | It's still planning or waiting for RViz. Wait for `Keyboard mode: waiting for keys`. RViz must be open, because the node starts its clock once something subscribes to `/joint_states`. |
| `Package 'unitree_drummer' has no executable 'drum_keys'` | Rebuild (step 1) and source `install/setup.bash` again. |
| No sound | Check the launch log for `No audio player found`. If you see it, install one with `sudo apt install pulseaudio-utils`. In a VM, also check that the VM's audio output is enabled. Look for `stick missed` warnings too: a miss makes no sound. |
| Strikes land late or miss the drum | The node advances the robot a fixed 10 ms per update. If the computer can't keep its 100 Hz loop, for example a slow VM with RViz, the robot falls behind. Close other programs or give the VM more CPU. |
