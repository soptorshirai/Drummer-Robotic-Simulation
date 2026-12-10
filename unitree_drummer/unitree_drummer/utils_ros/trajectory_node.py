"""Publish an RViz-only G1 joint state on a regular ROS timer."""

from concurrent.futures import ThreadPoolExecutor
from itertools import groupby
from math import isclose, isfinite
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray

from .TrajectoryUtils import goto
from .fail_flash import fail_flash, robot_flash_markers
from ..kinematics import DrummerKinematics
from ..sequencing.drum_targets_sequencing import DRUM_TARGETS
from ..sequencing.assign_arms_sequencing import assign_arms_sequencing
from ..sequencing.songs_sequencing import (
    runaway_baby_beat_line, whiplash_beat_line, ba_dum_tss_beat_line, BA_DUM_TSS_PATTERN,
    sweater_weather_beat_line, simple_man_beat_line, nothing_else_matters_beat_line,
    back_in_black_beat_line, back_in_black_full_beat_line,
)
from ..sequencing.live_hits_sequencing import schedule_live_hit, schedule_live_pattern
from ..primary_task.approach_trajectory_primarytask import approach_trajectory_primarytask, SPLINES
from ..primary_task.approach_trajectory_primarytask import approach_duration


DOWNSTROKE_S = 0.15
RECOVERY_S = 0.20
HIT_TOLERANCE = 0.02  # m: a stroke only counts (and makes a sound) if the tip gets this close

# Edge case: two drum positionsthat are unreachable by both arms, but are included to test the planner's handling of infeasible notes.
UNREACHABLE_EDGE_CASE = (
    (1.0, 'snare_head'),
    (1.0, 'floor_tom_head'),
    (3.0, 'crash_head'),
    (3.0, 'ride_head'),
    (5.0, 'snare_head'),
    (5.0, 'left_rack_tom_head'),
)

# Two 0.5 s note intervals compare large travel with nearby targets.
# The first pair (crash -> floor tom) is far apart; the second pair
# (left rack tom -> right rack tom) is close. Compare their planner log entries.
TIMES_EDGE_CASE = (
    (1.0, 'snare_head'),
    (1.0, 'floor_tom_head'),
    (1.5, 'crash_head'),
    (3.0, 'left_rack_tom_head'),
    (3.5, 'right_rack_tom_head'),
)

# Each simultaneous pair is on one side of the robot, so one arm must cross.
# The 3 s gap gives enough approach time to isolate the crossover behavior.
CROSS_EDGE_CASE = (
    (2.0, 'floor_tom_head'),
    (2.0, 'left_rack_tom_head'),
    (2.5, 'floor_tom_head'),
    (2.5, 'left_rack_tom_head'),
    (3.0, 'floor_tom_head'),
    (3.0, 'left_rack_tom_head'),
    (4.0, 'left_rack_tom_head'),
    (4.0, 'snare_head'),
)

# Singularity stress chart: these targets sit near the edges of the kit's
# workspace. The 3 s spacing gives time to reach each one; watch the planner's
# condition, error, and speed values. This stresses singularity handling but
# does not guarantee an exact singular configuration.
SINGULARITY_EDGE_CASE = (
    (2.0, 'hi_hat_head'),
    (5.0, 'crash_head'),
    (8.0, 'ride_head'),
    (11.0, 'floor_tom_head'),
)
# Runaway Baby (Bruno Mars) at 164 BPM: ride on every quarter, snare on 2 and 4.
RUNAWAY_BABY = runaway_baby_beat_line()
# Whiplash solo (the film's "Caravan" ending) at 330 BPM, simplified: beats 1 and 3 only.
WHIPLASH = whiplash_beat_line()
# "Ba dum tss" joke sting: snare, snare, crash.
BA_DUM_TSS = ba_dum_tss_beat_line()
# Sweater Weather (The Neighbourhood) at 124 BPM: hi-hat verse, ride chorus, snare on 2 and 4.
SWEATER_WEATHER = sweater_weather_beat_line()
# Simple Man (Lynyrd Skynyrd) at about 60 BPM: hi-hat verse, crash + ride chorus, tom fills.
SIMPLE_MAN = simple_man_beat_line()
# Nothing Else Matters (Metallica) in 6/8, eighths at 142/min: hi-hat verse, crash + snare chorus.
NOTHING_ELSE_MATTERS = nothing_else_matters_beat_line()
# Back in Black (AC/DC) at 94 BPM: hi-hat count-in and verse, crash chorus, snare on 2 and 4.
BACK_IN_BLACK = back_in_black_beat_line()
# Back in Black with every hi-hat eighth, slowed to 85 BPM so all of it lands.
BACK_IN_BLACK_FULL = back_in_black_full_beat_line()

# Notes are (elapsed seconds, drum). Equal timestamps play together.
BEAT_LINE = RUNAWAY_BABY  # switch this to WHIPLASH, BA_DUM_TSS, SWEATER_WEATHER, SIMPLE_MAN, NOTHING_ELSE_MATTERS, BACK_IN_BLACK, BACK_IN_BLACK_FULL or an edge case (e.g. SINGULARITY_EDGE_CASE)

class TrajectoryNode(Node):
    def __init__(self, planner):
        super().__init__('drummer')
        description = self.declare_parameter('robot_description', '').value
        previous_recovery_end = 0.0
        for beat_time, group in groupby(BEAT_LINE, key=lambda beat: beat[0]):
            drums = [drum for _, drum in group]
            if len(drums) > 2:
                raise ValueError(f'At most two notes can play at {beat_time}s')
            for drum in drums:
                if drum not in DRUM_TARGETS:
                    raise ValueError(f'Unknown drum target {drum!r}')
            start = beat_time - DOWNSTROKE_S
            if not isfinite(beat_time) or (
                start < previous_recovery_end
                and not isclose(start, previous_recovery_end, rel_tol=0.0, abs_tol=1e-12)
            ):
                raise ValueError(f'Beat at {beat_time}s leaves no room for its full stroke')
            previous_recovery_end = beat_time + RECOVERY_S

        # Define joint names in the same order as the published joint angles.
        robot = ET.fromstring(description)
        self.jointnames = [
            joint.attrib['name'] for joint in robot.findall('joint')
            if joint.attrib['type'] != 'fixed'
        ]

        # Set up the kinematics for the waist and arms.
        self.active_indices = tuple(
            i for i, name in enumerate(self.jointnames)
            if name.startswith('waist_')
            or any(part in name for part in ('_shoulder_', '_elbow_', '_wrist_'))
        )
        self.active_joints = tuple(self.jointnames[i] for i in self.active_indices)
        self.kinematics = DrummerKinematics(description, self.active_joints)

        # Define the initial seated pose and copy it into the joint command.
        self.q0 = np.zeros(len(self.jointnames))
        for side in ('left', 'right'):
            self.q0[self.jointnames.index(f'{side}_hip_pitch_joint')] = -1.57
            self.q0[self.jointnames.index(f'{side}_knee_joint')] = 1.57
        self.qc = self.q0.copy()
        self.dt = 0.01
        start = {self.jointnames[i]: float(self.q0[i]) for i in self.active_indices}
        # Use this initial seated command as the normal-pose reference.
        self.kinematics.set_normal_pose(start)

        # Publish the seated pose while the planner works from a separate command.
        self.pubjoint = self.create_publisher(JointState, 'joint_states', 10)
        self.start_time = None
        self.approach_starts = {}  # (beat time, arm) -> starting tip position
        self.beat_line = ()

        # Keyboard mode: ignore BEAT_LINE and play hits sent by the drum_keys UI.
        self.keyboard = self.declare_parameter('keyboard', False).value
        self.window_starts = {}  # beat time -> approach start, for live hits

        # Hit events (drum name on /drum_hit) for the drum_sounds node
        self.pubhit = self.create_publisher(String, 'drum_hit', 10)
        self.last_elapsed = -1.0
        # Red flash in RViz (/drum_fail) when a note is skipped, dropped or missed
        # Off by default. Turn on with flash:=true, or while running: ros2 param set /drummer flash true
        self.declare_parameter('flash', False)

        # Spline profile for every stroke (approach, downstroke, recovery): spline:=cubic|quintic
        self.spline = self.declare_parameter('spline', 'cubic').value
        if self.spline not in SPLINES:
            raise ValueError(f'spline must be one of {sorted(SPLINES)}, not {self.spline!r}')
        self.pubfail = self.create_publisher(MarkerArray, 'drum_fail', 10)
        self.flash_markers = robot_flash_markers(description)
        self.skipped = ()  # (beat time, drum) the planner could not reach
        if self.keyboard:
            self.create_subscription(String, 'drum_key', self.on_drum_key, 10)
            self.pubstatus = self.create_publisher(String, 'drum_key_status', 10)

        beats = () if self.keyboard else BEAT_LINE
        self.get_logger().info(f'Planning arms for {len(beats)} beats...')
        self.plan = planner.submit(
            assign_arms_sequencing, self.kinematics, beats, start,
            DOWNSTROKE_S, RECOVERY_S, self.dt, self.spline,
        )
        self.timer = self.create_timer(self.dt, self.update)

    # def scheduled_targets(self, elapsed, previous):
    #     """Return the tip references for the current beat group."""
    #     window_start = 0.0
    #     targets = {}
    #     for beat_time, group in groupby(self.beat_line, key=lambda beat: beat[0]):
    #         downstroke_start = beat_time - DOWNSTROKE_S
    #         recovery_end = beat_time + RECOVERY_S
    #         targets = {}
    #         for _, drum, arm in group:
    #             drum_target = DRUM_TARGETS[drum]
    #             hover = np.asarray(drum_target.hover, dtype=float)
    #             contact = np.asarray(drum_target.contact, dtype=float)
    #             if elapsed < downstroke_start:
    #                 key = (beat_time, arm)
    #                 if key not in self.approach_starts:
    #                     self.approach_starts[key] = self.kinematics.tip_position(previous, arm)
    #                 reference = approach_trajectory_primarytask(
    #                     elapsed - window_start, downstroke_start - window_start,
    #                     self.approach_starts[key], hover,
    #                 )
    #             elif elapsed < beat_time:
    #                 reference = goto(elapsed - downstroke_start, DOWNSTROKE_S, hover, contact)
    #             elif elapsed < recovery_end:
    #                 reference = goto(elapsed - beat_time, RECOVERY_S, contact, hover)
    #             else:
    #                 reference = (hover, np.zeros(3))
    #             targets[arm] = reference
    #         if elapsed < recovery_end:
    #             break
    #         window_start = recovery_end
    #     return targets


    def scheduled_targets(self, elapsed, previous):
        """Return the tip references for the current beat group,
        and the drum-avoidance weight + target drum for each arm."""
        window_start = 0.0
        targets = {}
        avoid = {}                                                     # NEW
        for beat_time, group in groupby(self.beat_line, key=lambda beat: beat[0]):
            downstroke_start = beat_time - DOWNSTROKE_S
            recovery_end = beat_time + RECOVERY_S
            # Live hits start their approach at the key press, not at the previous hit.
            window_start = max(window_start, self.window_starts.get(beat_time, window_start))
            targets = {}
            avoid = {}                                                 # NEW
            for _, drum, arm in group:
                drum_target = DRUM_TARGETS[drum]
                hover = np.asarray(drum_target.hover, dtype=float)
                contact = np.asarray(drum_target.contact, dtype=float)
                weight = 0.0                                           # NEW: off unless approaching
                if elapsed < downstroke_start:
                    key = (beat_time, arm)
                    if key not in self.approach_starts:
                        self.approach_starts[key] = self.kinematics.tip_position(previous, arm)
                    reference = approach_trajectory_primarytask(
                        elapsed - window_start, downstroke_start - window_start,
                        self.approach_starts[key], hover, self.spline,
                    )
                    # NEW: full strength for the first 80% of the approach, fade to 0 at hover
                    T = approach_duration(downstroke_start - window_start)
                    progress = (elapsed - window_start) / T if T > 0 else 1.0
                    weight = float(np.clip((1.0 - progress) / 0.2, 0.0, 1.0))
                elif elapsed < beat_time:
                    reference = SPLINES[self.spline](
                        elapsed - downstroke_start, DOWNSTROKE_S, hover, contact)
                elif elapsed < recovery_end:
                    reference = SPLINES[self.spline](elapsed - beat_time, RECOVERY_S, contact, hover)
                else:
                    reference = (hover, np.zeros(3))
                targets[arm] = reference
                avoid[arm] = (weight, drum)                            # NEW
            if elapsed < recovery_end:
                break
            window_start = recovery_end
        return targets, avoid                                          # NEW: two values

    def update(self):
        if self.plan is not None and self.plan.done():
            self.beat_line, plan_log = self.plan.result()
            self.plan = None
            self.skipped = tuple((e['time'], e['drum']) for e in plan_log if e['arm'] is None)
            for entry in plan_log:
                self.get_logger().info(format_plan_entry(entry))
            if self.keyboard:
                self.get_logger().info('Keyboard mode: waiting for keys from drum_keys.')
            else:
                self.get_logger().info(
                    f'Playing {len(self.beat_line)} of {len(BEAT_LINE)} beats.'
                )

        now = self.get_clock().now()
        if self.plan is None and self.start_time is None and self.pubjoint.get_subscription_count():
            self.start_time = now
        if self.start_time is not None and (self.beat_line or self.skipped):
            previous = {
                self.jointnames[i]: float(self.qc[i]) for i in self.active_indices
            }
            elapsed = (now - self.start_time).nanoseconds / 1e9
            command = previous
            if self.beat_line:
                targets, avoid = self.scheduled_targets(elapsed, previous)
                command = self.kinematics.move_tips(targets, previous, self.dt, avoid=avoid)
                for i in self.active_indices:
                    self.qc[i] = command[self.jointnames[i]]
            self.publish_hits(self.last_elapsed, elapsed, command)
            self.last_elapsed = elapsed

        message = JointState()
        message.header.stamp = now.to_msg()
        message.name = self.jointnames
        message.position = self.qc.tolist()
        self.pubjoint.publish(message)

    def publish_hits(self, start, end, command):
        """Publish /drum_hit for every beat in (start, end] whose stick tip reached its drum."""
        for beat_time, drum, arm in self.beat_line:
            if not start < beat_time <= end:
                continue
            contact = np.asarray(DRUM_TARGETS[drum].contact, dtype=float)
            miss = np.linalg.norm(self.kinematics.tip_position(command, arm) - contact)
            if miss <= HIT_TOLERANCE:
                self.pubhit.publish(String(data=drum))
            else:
                self.get_logger().warn(
                    f'{arm} stick missed {drum} by {1000 * miss:.0f} mm at {beat_time:.2f}s'
                )
                self.flash_red(drum)
        for beat_time, drum in self.skipped:
            if start < beat_time <= end:
                self.get_logger().warn(f'could not reach {drum} at {beat_time:.2f}s')
                self.flash_red(drum)

    def flash_red(self, drum):
        """Flash the robot (and the drum it gave up on) red in RViz, if the flash parameter is on."""
        if not self.get_parameter('flash').value:
            return
        self.pubfail.publish(fail_flash(self.flash_markers, drum))

    def on_drum_key(self, message):
        """Keyboard mode: schedule one live hit on the requested drum."""
        drum = message.data
        if drum == 'ba_dum_tss':
            return self.play_pattern(drum, BA_DUM_TSS_PATTERN)
        if drum not in DRUM_TARGETS:
            return self.send_status(f'unknown drum {drum!r}')
        if self.start_time is None:
            return self.send_status('not ready: waiting for planning and RViz')

        now = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
        previous = {self.jointnames[i]: float(self.qc[i]) for i in self.active_indices}
        last_recovery_end = self.beat_line[-1][0] + RECOVERY_S if self.beat_line else 0.0
        # An arm with a hit still queued will be at that drum when this approach starts.
        planned_tips = {arm: DRUM_TARGETS[d].hover
                        for t, d, arm in self.beat_line if t + RECOVERY_S > now}
        hit = schedule_live_hit(self.kinematics, drum, previous, now,
                                last_recovery_end, DOWNSTROKE_S, planned_tips)
        if hit is None:
            self.flash_red(drum)
            return self.send_status(f'busy: {drum} dropped (too many hits queued)')

        beat_time, arm, window_start = hit
        self.window_starts[beat_time] = window_start
        self.beat_line = self.beat_line + ((beat_time, drum, arm),)
        self.send_status(f'{drum} -> {arm} arm in {beat_time - now:.2f}s')

    def play_pattern(self, name, pattern):
        """Keyboard mode: schedule a fixed rhythm (ba dum tss) with exact spacing."""
        if self.start_time is None:
            return self.send_status('not ready: waiting for planning and RViz')
        now = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
        previous = {self.jointnames[i]: float(self.qc[i]) for i in self.active_indices}
        last_recovery_end = self.beat_line[-1][0] + RECOVERY_S if self.beat_line else 0.0
        planned_tips = {arm: DRUM_TARGETS[d].hover
                        for t, d, arm in self.beat_line if t + RECOVERY_S > now}
        hits = schedule_live_pattern(self.kinematics, pattern, previous, now, last_recovery_end,
                                     DOWNSTROKE_S, RECOVERY_S, planned_tips)
        if hits is None:
            self.flash_red(pattern[0][0])
            return self.send_status(f'busy: {name} dropped (too many hits queued)')
        for beat_time, drum, arm, window_start in hits:
            self.window_starts[beat_time] = window_start
            self.beat_line = self.beat_line + ((beat_time, drum, arm),)
        self.send_status(f'{name} -> starts in {hits[0][0] - now:.2f}s')

    def send_status(self, text):
        self.get_logger().info(text)
        self.pubstatus.publish(String(data=text))


def format_plan_entry(entry):
    """One log line for a planned beat: the choice, or why it was skipped."""
    def arm_summary(arm):
        cost, terms, info, _ = entry['results'][arm]
        parts = ' '.join(f'{name[:5]}={value:.2f}' for name, value in terms.items())
        return (f"{arm[0].upper()} cost={cost:.2f} [{parts}] "
                f"err={1000 * info['error']:.0f}mm speed={100 * info['speed']:.0f}%")

    head = f"t={entry['time']:.2f}s {entry['drum']}"
    arms = ' | '.join(arm_summary(arm) for arm in ('left', 'right'))
    if entry.get('fallback'):
        if entry['arm'] is None:
            return f"{head} -> skipped; lower-cost simultaneous note selected | {arms}"
        status = 'single-hit fallback' if entry.get('fallback_feasible') else 'best-effort single-hit fallback'
        return f"{head} -> {entry['arm']} ({status}; partner skipped) | {arms}"
    if entry.get('paired') and entry['arm'] is None:
        return f"{head} -> SKIPPED: neither two-arm assignment is feasible | {arms}"
    if entry['arm'] is None:
        return (f"{head} -> SKIPPED: neither arm reaches hover within "
                f"{entry['window']:.2f}s at legal joint speed | {arms}")
    return f"{head} -> {entry['arm']} (window {entry['window']:.2f}s) | {arms}"


def main(args=None):
    rclpy.init(args=args)
    try:
        with ThreadPoolExecutor(max_workers=1) as planner:
            node = TrajectoryNode(planner)
            try:
                rclpy.spin(node)
            finally:
                node.destroy_node()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
