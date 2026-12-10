# Rendering videos of the drummer

`render_video.py` makes an MP4 of the robot playing, with drum sounds, without running ROS or RViz. These are the videos in [demo_videos](../demo_videos).

## How it works

1. **Simulation.** It runs the node's own motion code at the node's 10 ms step: the arm planner (`assign_arms_sequencing`), `TrajectoryNode.scheduled_targets` and `DrummerKinematics.move_tips`. Keyboard presses go through `schedule_live_hit`, as with `/drum_key`. Only ROS timing is left out.
2. **Hits and red flashes.** A note is a hit if the stick tip is within `HIT_TOLERANCE` (2 cm) of the contact point at the beat time, the same rule as `publish_hits`. Notes the planner skips, strokes that miss, and dropped key presses flash the robot red, as `flash:=true` does in RViz.
3. **Drawing.** For each frame it walks the URDF joint tree from the pelvis to place every link, then draws the robot's meshes (the 1.1× scaled G1, as the launch file builds it) and the drum kit off-screen with PyVista. A yellow disc glows on each drum that is hit.
4. **Sound and encoding.** Each hit's sound comes from `drum_sounds_node.synthesize`, the sounds the `drum_sounds` node plays. ffmpeg joins the frames (30 fps) and audio into an H.264/AAC MP4.

With `--view both`, the default, the angled and front views are drawn from the same simulation and placed side by side (1920×540). Otherwise the output is a single 1280×720 view.

## Requirements

- The ROS Jazzy environment, because `trajectory_node.py` imports `rclpy`. On the Mac that is the `ros_jazzy` conda env.
- `pip install pyvista trimesh`
- `ffmpeg` on the `PATH`

Run it from the repository root. A 30 s song takes a few minutes, mostly for drawing.

## Examples

```bash
# A song, with its name and tempo as the only text
python tools/render_video.py demo_videos/sweater_weather.mp4 --beat-line SWEATER_WEATHER \
    --title "Sweater Weather - 124 BPM" --text title

# An edge case with the quintic spline: name on top, drum names flashing on each hit
python tools/render_video.py demo_videos/edge_cases/quintic/3_crossover.mp4 --beat-line CROSS_EDGE_CASE \
    --spline quintic --title "Edge case 3: Arm crossover"

# A song at another tempo; notes too fast for the robot flash red
python tools/render_video.py demo_videos/back_in_black_full_94bpm_red_flashes.mp4 \
    --beat-line BACK_IN_BLACK_FULL --bpm 94 --title "Back in Black - 94 BPM" --text title

# All 21 two-drum pairs, only the drum names as text
python tools/render_video.py demo_videos/drum_pairs.mp4 --pairs --text drums

# Pairs with the arms forced to cross, with a status line saying which fail
python tools/render_video.py demo_videos/edge_cases/quintic/3b_forced_crossover.mp4 --crossover \
    --spline quintic --title "Forced arm crossover: every drum pair" --text title,status

# Keyboard mode: a scripted key press on every drum, showing the key
python tools/render_video.py demo_videos/keyboard_demo.mp4 --keyboard --text title,drums,keys \
    --title "Keyboard mode"
```

## Options

| Option | What it does |
|---|---|
| `--beat-line NAME` | Plays a beat line from `trajectory_node.py`: a song (`RUNAWAY_BABY`, `WHIPLASH`, `SWEATER_WEATHER`, `SIMPLE_MAN`, `NOTHING_ELSE_MATTERS`, `BACK_IN_BLACK`, `BACK_IN_BLACK_FULL`, `BA_DUM_TSS`) or an edge case (`UNREACHABLE_EDGE_CASE`, `TIMES_EDGE_CASE`, `CROSS_EDGE_CASE`, `SINGULARITY_EDGE_CASE`) |
| `--keyboard` | The key-press demo (`KEYBOARD_PRESSES` at the top of the script) |
| `--pairs` | Every pair of drums hit at once, 2.5 s apart, with the planner choosing the arms |
| `--crossover` | Every pair with the arms forced to cross (right arm on the drum further left). This overrides the planner, which would not cross them, to show which crossings fail |
| `--bpm` | Plays a song at another tempo. Works for song functions in `songs_sequencing.py` that take `bpm`, currently `BACK_IN_BLACK_FULL`. Notes closer together than the 0.35 s stroke are dropped and flash red; the node itself would refuse such a beat line |
| `--spline cubic\|quintic` | Stroke spline, like the `spline:=` launch argument (default `cubic`) |
| `--view angled\|front\|both` | Camera (default `both`, side by side) |
| `--text` | Labels on the angled view, comma separated: `title`, `drums` (names of the drums just hit, bottom left), `status` (pair result line for `--pairs` and `--crossover`), `caption`, `keys` (key pressed, keyboard demo), `reach` ("can't reach ..." on a red flash). Or `none` or `all`. Default `title,drums`. With `--view both` the front view has no text |
| `--title`, `--caption` | Text for `title` and `caption`; `\|` starts a new caption line |
| `--g1-scale`, `--kit-z` | Robot scale and kit height, as the launch arguments (defaults 1.1 and −0.65) |

The camera positions are in `CAMERAS` at the top of the script, in the pelvis frame. The script prints how many hits landed and how many notes flashed red; for `--pairs` and `--crossover` it also prints each pair's result.
