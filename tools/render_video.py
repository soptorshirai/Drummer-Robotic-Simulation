#!/usr/bin/env python3
"""Render an MP4 of the drummer, with drum sounds, without ROS or RViz running.

The robot is simulated with the node's own code: the arm planner
(assign_arms_sequencing), TrajectoryNode.scheduled_targets and
DrummerKinematics.move_tips, stepped at the node's dt. Hits use the node's rule
(stick tip within HIT_TOLERANCE of the contact point at the beat time). The
frames are drawn off-screen with PyVista from the URDF meshes, the drum sounds
come from drum_sounds_node.synthesize, and ffmpeg joins them into an MP4.

See tools/README.md for examples. Quick start (in the ROS environment):

    python tools/render_video.py demo_videos/runaway_baby.mp4 --beat-line RUNAWAY_BABY \\
        --title "Runaway Baby - 164 BPM"
"""
import argparse
import importlib.util
import inspect
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from itertools import combinations, groupby
from pathlib import Path
from types import SimpleNamespace

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / 'unitree_drummer'))

from unitree_drummer.kinematics import DrummerKinematics  # noqa: E402
from unitree_drummer.utils_ros import trajectory_node as tn  # noqa: E402
from unitree_drummer.utils_ros import drum_sounds_node as ds  # noqa: E402
from unitree_drummer.sequencing import live_hits_sequencing as lh  # noqa: E402
from unitree_drummer.sequencing import songs_sequencing as songs  # noqa: E402
from unitree_drummer.sequencing.assign_arms_sequencing import assign_arms_sequencing  # noqa: E402
from unitree_drummer.sequencing.choose_arm_sequencing import approach_cost  # noqa: E402
from unitree_drummer.sequencing.drum_targets_sequencing import DRUM_TARGETS  # noqa: E402

FPS = 30
FLASH_S = 0.4  # red flash length, as in fail_flash.py
CAMERAS = {    # (position, focal point, view up) in the pelvis frame
    'angled': [(-1.0, -1.45, 1.45), (0.5, 0.0, 0.0), (0, 0, 1)],
    'front': [(1.9, 0.0, 1.65), (0.32, 0.0, 0.08), (0, 0, 1)],
}
TEXT_ITEMS = ('title', 'drums', 'status', 'caption', 'keys', 'reach')
LABELS = {'crash_head': 'Crash', 'hi_hat_head': 'Hi-hat', 'snare_head': 'Snare',
          'left_rack_tom_head': 'Tom 1', 'right_rack_tom_head': 'Tom 2',
          'floor_tom_head': 'Floor tom', 'ride_head': 'Ride'}
KEY_OF = {'crash_head': 'c', 'hi_hat_head': 'h', 'snare_head': 's', 'left_rack_tom_head': 't',
          'right_rack_tom_head': 'y', 'floor_tom_head': 'f', 'ride_head': 'r'}
# Key presses for --keyboard: (seconds, drum), one of every drum
KEYBOARD_PRESSES = [(0.6, 'snare_head'), (1.6, 'snare_head'), (2.2, 'hi_hat_head'), (3.0, 'crash_head'),
                    (4.0, 'left_rack_tom_head'), (4.6, 'right_rack_tom_head'), (5.3, 'floor_tom_head'),
                    (6.2, 'ride_head'), (7.0, 'snare_head'), (7.4, 'floor_tom_head'), (7.8, 'crash_head')]
PAIR_GAP_S, PAIR_START_S = 2.5, 2.0


# ---------- robot model, scaled like the launch file ----------
def load_launch_module():
    spec = importlib.util.spec_from_file_location(
        'drummer_launch', REPO / 'unitree_drummer/launch/drummer.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Robot:
    def __init__(self, g1_scale):
        launch = load_launch_module()
        self.description = launch.scaled_g1_description(
            REPO / 'g1_description/urdf/g1_29dof.urdf', g1_scale)
        self.urdf = ET.fromstring(self.description)
        joints = [j.attrib['name'] for j in self.urdf.findall('joint') if j.attrib['type'] != 'fixed']
        self.active = tuple(n for n in joints if n.startswith('waist_')
                            or any(p in n for p in ('_shoulder_', '_elbow_', '_wrist_')))
        self.seated = {n: 0.0 for n in joints}
        for side in ('left', 'right'):
            self.seated[f'{side}_hip_pitch_joint'] = -1.57
            self.seated[f'{side}_knee_joint'] = 1.57
        self.joints = [(j.find('parent').get('link'), j.find('child').get('link'),
                        origin_T(j.find('origin')),
                        [float(v) for v in (j.find('axis').get('xyz') if j.find('axis') is not None
                                            else '1 0 0').split()],
                        j.get('type'), j.get('name')) for j in self.urdf.findall('joint')]

    def kinematics(self):
        kin = DrummerKinematics(self.description, self.active)
        kin.set_normal_pose({n: 0.0 for n in self.active})
        return kin

    def link_poses(self, q):
        """4x4 pose of every link in the pelvis frame for joint values q (legs seated)."""
        poses = {'pelvis': np.eye(4)}
        changed = True
        while changed:
            changed = False
            for parent, child, T0, axis, jtype, name in self.joints:
                if parent in poses and child not in poses:
                    T = poses[parent] @ T0
                    if jtype in ('revolute', 'continuous'):
                        T = T @ axis_T(axis, q.get(name, self.seated.get(name, 0.0)))
                    poses[child] = T
                    changed = True
        return poses


def rpy_matrix(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
            @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
            @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))


def origin_T(origin):
    T = np.eye(4)
    if origin is not None:
        T[:3, :3] = rpy_matrix([float(v) for v in origin.get('rpy', '0 0 0').split()])
        T[:3, 3] = [float(v) for v in origin.get('xyz', '0 0 0').split()]
    return T


def axis_T(axis, angle):
    axis = np.asarray(axis) / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    T = np.eye(4)
    T[:3, :3] = np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * K @ K
    return T


# ---------- simulation: the node's update loop without ROS ----------
def simulate(robot, kin, spline, beat_line=(), presses=(), duration=10.0):
    """Step the node's motion code at its dt. Returns (states, hits, misses, keys).

    beat_line is ((time, drum, arm), ...) as the planner returns it.
    presses are (time, drum) key presses, scheduled like on_drum_key.
    """
    dt = 0.01
    q = {n: 0.0 for n in robot.active}
    node = SimpleNamespace(beat_line=tuple(beat_line), approach_starts={}, window_starts={},
                           kinematics=kin, spline=spline)
    presses = list(presses)
    states, hits, misses, keys, last = [], [], [], [], -1.0
    for k in range(int(round(duration / dt))):
        now = k * dt
        while presses and presses[0][0] <= now:
            _, drum = presses.pop(0)
            keys.append((now, drum))
            last_recovery_end = node.beat_line[-1][0] + tn.RECOVERY_S if node.beat_line else 0.0
            planned = {a: DRUM_TARGETS[d].hover for t, d, a in node.beat_line if t + tn.RECOVERY_S > now}
            hit = lh.schedule_live_hit(kin, drum, q, now, last_recovery_end, tn.DOWNSTROKE_S, planned)
            if hit:
                beat_time, arm, window_start = hit
                node.window_starts[beat_time] = window_start
                node.beat_line += ((beat_time, drum, arm),)
            else:
                misses.append((now, drum))
        if node.beat_line:
            targets, avoid = tn.TrajectoryNode.scheduled_targets(node, now, q)
            q = kin.move_tips(targets, q, dt, avoid=avoid)
            for beat_time, drum, arm in node.beat_line:      # same rule as publish_hits
                if last < beat_time <= now:
                    miss = np.linalg.norm(kin.tip_position(q, arm) - np.asarray(DRUM_TARGETS[drum].contact))
                    (hits if miss <= tn.HIT_TOLERANCE else misses).append((now, drum))
            last = now
        states.append(dict(q))
    return states, hits, misses, keys


def playable(beats):
    """Split a beat line into notes the node accepts and notes too close to the previous stroke.

    The node refuses a beat line whose strokes overlap; here the overlapping notes are
    dropped instead (and flash red), so a too-fast song can still be shown.
    """
    kept, too_fast, recovery_end = [], [], -np.inf
    for beat_time, group in groupby(beats, key=lambda beat: beat[0]):
        group = list(group)
        if beat_time - tn.DOWNSTROKE_S >= recovery_end - 1e-9:
            kept += group
            recovery_end = beat_time + tn.RECOVERY_S
        else:
            too_fast += group
    return tuple(kept), too_fast


def beat_line_for(name, bpm=None):
    """A beat line from trajectory_node (e.g. SWEATER_WEATHER), optionally at another tempo."""
    if bpm is None:
        if not hasattr(tn, name):
            sys.exit(f'unknown beat line {name!r}: use a name from trajectory_node.py, e.g. RUNAWAY_BABY')
        return getattr(tn, name)
    function = getattr(songs, f'{name.lower()}_beat_line', None)
    if function is None or 'bpm' not in inspect.signature(function).parameters:
        sys.exit(f'--bpm needs a song function with a bpm argument; {name.lower()}_beat_line has none')
    return function(bpm=bpm)


# ---------- scenes ----------
def run_beat_line(robot, spline, name, bpm):
    kin = robot.kinematics()
    beats, too_fast = playable(beat_line_for(name, bpm))
    if too_fast:
        print(f'{len(too_fast)} notes are too close to the previous stroke for the robot; they flash red')
    line, log = assign_arms_sequencing(kin, beats, {n: 0.0 for n in robot.active},
                                       tn.DOWNSTROKE_S, tn.RECOVERY_S, 0.01, spline)
    states, hits, misses, keys = simulate(robot, kin, spline, line, duration=beats[-1][0] + 1.5)
    fails = misses + list(too_fast) + [(e['time'], e['drum']) for e in log if e['arm'] is None]
    return states, hits, sorted(fails), keys, []


def run_keyboard(robot, spline):
    kin = robot.kinematics()
    states, hits, misses, keys = simulate(robot, kin, spline, presses=KEYBOARD_PRESSES, duration=9.5)
    return states, hits, misses, keys, []


def run_pairs(robot, spline):
    """Every two-drum pair hit at once, PAIR_GAP_S apart, with the planner choosing the arms."""
    kin = robot.kinematics()
    pairs = list(combinations(DRUM_TARGETS, 2))
    beats = tuple((PAIR_START_S + i * PAIR_GAP_S, d) for i, pair in enumerate(pairs) for d in pair)
    line, log = assign_arms_sequencing(kin, beats, {n: 0.0 for n in robot.active},
                                       tn.DOWNSTROKE_S, tn.RECOVERY_S, 0.01, spline)
    states, hits, misses, keys = simulate(robot, kin, spline, line, duration=beats[-1][0] + 2.0)
    status = []
    for i, (a, b) in enumerate(pairs):
        t = PAIR_START_S + i * PAIR_GAP_S
        landed = {d for ht, d in hits if abs(ht - t) < 0.05}
        arms = {e['drum']: e['arm'] for e in log if e['time'] == t}
        if {a, b} <= landed:
            text = f"{LABELS[a]} + {LABELS[b]}: both hit"
        else:
            lost = ', '.join(LABELS[d] for d in (a, b) if d not in landed)
            why = 'skipped by planner' if None in (arms[a], arms[b]) else 'missed'
            text = f"{LABELS[a]} + {LABELS[b]}: can't do both - {lost} {why}"
        status.append((t - 1.6, t + 0.9, text, {a, b} <= landed))
        print(text)
    print(f"{sum(ok for *_, ok in status)} of {len(pairs)} pairs land")
    fails = misses + [(e['time'], e['drum']) for e in log if e['arm'] is None]
    return states, hits, sorted(fails), keys, status


def run_crossover(robot, spline):
    """Every pair with the arms forced to cross (right arm on the drum further left).

    Bypasses the planner's arm choice, to show which crossings fail.
    """
    kin = robot.kinematics()
    pairs = []
    for a, b in combinations(DRUM_TARGETS, 2):
        pairs.append((a, b) if DRUM_TARGETS[a].contact[1] > DRUM_TARGETS[b].contact[1] else (b, a))
    line = tuple((PAIR_START_S + i * PAIR_GAP_S, d, arm) for i, (on_left, on_right) in enumerate(pairs)
                 for d, arm in ((on_left, 'right'), (on_right, 'left')))
    states, hits, misses, keys = simulate(robot, kin, spline, line, duration=line[-1][0] + 2.0)
    start = {n: 0.0 for n in robot.active}
    status = []
    for i, (on_left, on_right) in enumerate(pairs):
        t = PAIR_START_S + i * PAIR_GAP_S
        k = int(round(t / 0.01))
        errors = {d: 1000 * min(np.linalg.norm(kin.tip_position(states[j], arm)
                                               - np.asarray(DRUM_TARGETS[d].contact))
                                for j in range(k - 3, k + 4))
                  for d, arm in ((on_left, 'right'), (on_right, 'left'))}
        ok = all(e <= 1000 * tn.HIT_TOLERANCE for e in errors.values())
        if ok:
            text = f"R {LABELS[on_left]} / L {LABELS[on_right]}: both land"
        else:
            bad = ', '.join(f"{LABELS[d]} off by {e:.0f} mm" for d, e in errors.items()
                            if e > 1000 * tn.HIT_TOLERANCE)
            text = f"R {LABELS[on_left]} / L {LABELS[on_right]}: fails - {bad}"
        cost, _, _, _ = approach_cost(kin, {'right': DRUM_TARGETS[on_left].hover,
                                            'left': DRUM_TARGETS[on_right].hover}, start, 0.01, 1.5, spline)
        print(f"{text:70s} planner: {'feasible' if np.isfinite(cost) else 'rejects'}")
        status.append((t - 1.6, t + 0.9, text, ok))
    print(f"{sum(ok for *_, ok in status)} of {len(pairs)} crossed pairs land")
    return states, hits, sorted(misses), keys, status


# ---------- drawing ----------
def scene_meshes(robot):
    import pyvista as pv
    import trimesh

    materials = {m.get('name'): m.find('color') for m in robot.urdf.findall('material')}
    parts = []
    for link in robot.urdf.findall('link'):
        for visual in link.findall('visual'):
            shape = visual.find('geometry')[0]
            if shape.tag == 'mesh':
                path = shape.get('filename').replace('package://g1_description/',
                                                     str(REPO / 'g1_description') + '/')
                mesh = trimesh.load(path, force='mesh')
                mesh.apply_scale([float(s) for s in shape.get('scale', '1 1 1').split()])
            elif shape.tag == 'cylinder':
                mesh = trimesh.creation.cylinder(float(shape.get('radius')), float(shape.get('length')))
            elif shape.tag == 'box':
                mesh = trimesh.creation.box([float(v) for v in shape.get('size').split()])
            elif shape.tag == 'sphere':
                mesh = trimesh.creation.icosphere(radius=float(shape.get('radius')))
            else:
                continue
            mesh.apply_transform(origin_T(visual.find('origin')))
            material = visual.find('material')
            color = None if material is None else (material.find('color') if material.find('color') is not None
                                                   else materials.get(material.get('name')))
            rgb = [float(v) for v in color.get('rgba').split()[:3]] if color is not None else [0.7, 0.7, 0.72]
            if 'drumstick' in link.get('name'):
                rgb = [0.85, 0.65, 0.4]   # wood
            parts.append((link.get('name'), pv.wrap(mesh), np.array(rgb)))
    return parts


def kit_mesh(kit_z):
    """The drum kit placed like the launch file: drum_kit.urdf's visual, kit_z below the pelvis."""
    import pyvista as pv
    import trimesh

    visual = ET.parse(REPO / 'drum_kit/drum_kit.urdf').getroot().find("link[@name='drum_kit_base']/visual")
    mesh = trimesh.load(REPO / 'drum_kit/drum-kit.stl', force='mesh')
    base = np.eye(4)
    base[2, 3] = kit_z
    mesh.apply_transform(base @ origin_T(visual.find('origin')))
    rgb = [float(v) for v in visual.find('material/color').get('rgba').split()[:3]]
    return pv.wrap(mesh), rgb


def head_disc(drum):
    import pyvista as pv

    target = DRUM_TARGETS[drum]
    contact = np.asarray(target.contact)
    normal = np.asarray(target.hover) - contact
    return pv.Disc(center=contact + 0.004 * normal / np.linalg.norm(normal), inner=0.0, outer=0.07,
                   normal=normal, c_res=48)


def draw(robot, states, hits, fails, keys, status, view, text, title, caption, kit_z, size, frames_dir):
    """Write one PNG per frame into frames_dir."""
    import pyvista as pv

    plotter = pv.Plotter(off_screen=True, window_size=size)
    plotter.set_background('#1d2127', top='#3a4250')
    kit, kit_rgb = kit_mesh(kit_z)
    plotter.add_mesh(kit, color=kit_rgb, smooth_shading=True, specular=0.3)
    plotter.add_mesh(pv.Plane(center=(0.3, 0, kit_z - 0.001), direction=(0, 0, 1), i_size=4, j_size=4),
                     color='#2b2f36')
    parts = [(link, plotter.add_mesh(mesh, color=rgb, smooth_shading=True, specular=0.4), rgb)
             for link, mesh, rgb in scene_meshes(robot)]
    red_discs = {d: plotter.add_mesh(head_disc(d), color='#ff2a2a', opacity=0.0, lighting=False)
                 for d in DRUM_TARGETS}
    yellow_discs = {d: plotter.add_mesh(head_disc(d), color='#ffd34d', opacity=0.0, lighting=False)
                    for d in DRUM_TARGETS}

    def label(enabled, *args, **kwargs):
        return plotter.add_text(*args, **kwargs) if enabled else None

    label('title' in text and title, title, position='upper_left', font_size=18, color='white')
    label('caption' in text and caption, (caption or '').replace('|', '\n'),
          position=(12, 555 if 'status' in text else 600), font_size=11, color='#c8d0dc')
    status_text = label('status' in text and status, '', position=(12, 615), font_size=17, color='white')
    drums_text = label('drums' in text, '', position='lower_left', font_size=22, color='#ffd34d')
    keys_text = label('keys' in text and keys, '', position='lower_right', font_size=16, color='#9fd3ff')
    reach_text = label('reach' in text, '', position='upper_right', font_size=18, color='#ff4040')
    plotter.camera_position = CAMERAS[view]
    plotter.camera.view_angle = 40

    dt = 0.01
    for i in range(int(len(states) * dt * FPS)):
        t = i / FPS
        q = states[min(int(round(t / dt)), len(states) - 1)]
        poses = robot.link_poses(q)
        failing = [(t - ft, d) for ft, d in fails if 0 <= t - ft < FLASH_S]
        red = max((1 - age / FLASH_S for age, _ in failing), default=0.0)
        for link, actor, rgb in parts:
            actor.user_matrix = poses[link]
            actor.GetProperty().SetColor(*((1 - red) * rgb + red * np.array([1.0, 0.08, 0.08])))
        for d, actor in red_discs.items():
            actor.GetProperty().SetOpacity(0.9 * red if any(dd == d for _, dd in failing) else 0.0)
        recent = [(ht, d) for ht, d in hits if 0 <= t - ht < 0.35]
        for d, actor in yellow_discs.items():
            ages = [t - ht for ht, dd in recent if dd == d]
            actor.GetProperty().SetOpacity(0.85 * max(0.0, 1 - min(ages) / 0.25) if ages else 0.0)
        if drums_text:
            drums_text.SetText(0, '  '.join(LABELS[d] for _, d in recent[-2:]))
        if keys_text:
            pressed = [(kt, d) for kt, d in keys if 0 <= t - kt < 0.6]
            keys_text.SetText(1, f'key {KEY_OF[pressed[-1][1]]}  ' if pressed else '')
        if reach_text:
            reach_text.SetText(3, f"can't reach {LABELS[failing[-1][1]]}" if failing else '')
        if status_text:
            current = [s for s in status if s[0] <= t < s[1]]
            status_text.SetInput(current[-1][2] if current else '')
            status_text.GetTextProperty().SetColor(
                *((0.45, 1.0, 0.5) if current and current[-1][3] else (1.0, 0.35, 0.35)))
        plotter.render()
        plotter.screenshot(str(frames_dir / f'{i:05d}.png'))
    plotter.close()


def write_audio(hits, seconds, path):
    """Each hit's synthesized drum sound at its hit time, as a WAV."""
    total = int(seconds * ds.SAMPLE_RATE)
    audio = np.zeros(total + 2 * ds.SAMPLE_RATE)
    sounds = {}
    for hit_time, drum in hits:
        sound = sounds.setdefault(drum, ds.synthesize(drum))
        start = int(hit_time * ds.SAMPLE_RATE)
        audio[start:start + len(sound)] += 0.5 * sound[:len(audio) - start]
    audio = audio[:total]
    audio *= 0.9 / max(1e-9, np.max(np.abs(audio)))
    ds.write_wav(path, audio)


def ffmpeg(*args):
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', *args], check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0],
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('output', type=Path, help='MP4 file to write')
    scene = parser.add_mutually_exclusive_group(required=True)
    scene.add_argument('--beat-line', metavar='NAME',
                       help='a beat line from trajectory_node.py, e.g. SWEATER_WEATHER or CROSS_EDGE_CASE')
    scene.add_argument('--keyboard', action='store_true', help='a scripted key-press demo of every drum')
    scene.add_argument('--pairs', action='store_true', help='all 21 two-drum pairs hit at once')
    scene.add_argument('--crossover', action='store_true', help='all pairs with the arms forced to cross')
    parser.add_argument('--bpm', type=float,
                        help='play the beat line at this tempo (songs whose function takes bpm, '
                             'e.g. BACK_IN_BLACK_FULL); notes too fast for the robot flash red')
    parser.add_argument('--spline', choices=('cubic', 'quintic'), default='cubic',
                        help='stroke spline, like the spline:= launch argument (default cubic)')
    parser.add_argument('--view', choices=('angled', 'front', 'both'), default='both',
                        help='camera; both puts angled and front side by side (default)')
    parser.add_argument('--text', default='title,drums',
                        help='labels on the angled view, comma separated, from: ' + ', '.join(TEXT_ITEMS)
                             + "; or none / all (default title,drums). The front view has none in both")
    parser.add_argument('--title', default='', help='title text (top left)')
    parser.add_argument('--caption', default='', help="caption under the title; '|' starts a new line")
    parser.add_argument('--g1-scale', type=float, default=1.1, help='robot scale, as the launch file (1.1)')
    parser.add_argument('--kit-z', type=float, default=-0.65, help='kit height below the pelvis (-0.65)')
    args = parser.parse_args()

    text = set(TEXT_ITEMS) if args.text == 'all' else set() if args.text == 'none' else set(args.text.split(','))
    if text - set(TEXT_ITEMS):
        parser.error(f'unknown --text items: {sorted(text - set(TEXT_ITEMS))}')
    if args.bpm is not None and not args.beat_line:
        parser.error('--bpm needs --beat-line')

    robot = Robot(args.g1_scale)
    if args.beat_line:
        result = run_beat_line(robot, args.spline, args.beat_line, args.bpm)
    elif args.keyboard:
        result = run_keyboard(robot, args.spline)
    elif args.pairs:
        result = run_pairs(robot, args.spline)
    else:
        result = run_crossover(robot, args.spline)
    states, hits, fails, keys, status = result
    seconds = len(states) * 0.01
    print(f'{len(hits)} hits, {len(fails)} red flashes; rendering {seconds:.1f} s...')

    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        write_audio(hits, seconds, tmp / 'audio.wav')
        views = ('angled', 'front') if args.view == 'both' else (args.view,)
        clips = []
        for view in views:
            frames = tmp / view
            frames.mkdir()
            view_text = text if view == views[0] else set()
            draw(robot, states, hits, fails, keys, status, view, view_text, args.title, args.caption,
                 args.kit_z, (1280, 720), frames)
            clips.append(frames / '%05d.png')
        args.output.parent.mkdir(parents=True, exist_ok=True)
        encode = ['-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '20', '-c:a', 'aac', '-b:a', '160k',
                  '-shortest', str(args.output)]
        if len(clips) == 1:
            ffmpeg('-framerate', str(FPS), '-i', str(clips[0]), '-i', str(tmp / 'audio.wav'), *encode)
        else:
            ffmpeg('-framerate', str(FPS), '-i', str(clips[0]), '-framerate', str(FPS), '-i', str(clips[1]),
                   '-i', str(tmp / 'audio.wav'), '-filter_complex',
                   '[0:v]scale=960:540[a];[1:v]scale=960:540[b];[a][b]hstack=inputs=2[v]',
                   '-map', '[v]', '-map', '2:a', *encode)
    print('wrote', args.output)


if __name__ == '__main__':
    main()
