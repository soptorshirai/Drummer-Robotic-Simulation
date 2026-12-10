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

from .TrajectoryUtils import goto
from ..kinematics import DrummerKinematics
from ..sequencing.drum_targets_sequencing import DRUM_TARGETS
from ..sequencing.assign_arms_sequencing import assign_arms_sequencing
from ..sequencing.songs_sequencing import runaway_baby_beat_line
from ..primary_task.approach_trajectory_primarytask import approach_trajectory_primarytask
from ..primary_task.approach_trajectory_primarytask import approach_duration


DOWNSTROKE_S = 0.15
RECOVERY_S = 0.20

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

# Notes are (elapsed seconds, drum). Equal timestamps play together.
BEAT_LINE = RUNAWAY_BABY  # switch this to test different edge cases (e.g. SINGULARITY_EDGE_CASE)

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
        self.get_logger().info(f'Planning arms for {len(BEAT_LINE)} beats...')
        self.plan = planner.submit(
            assign_arms_sequencing, self.kinematics, BEAT_LINE, start,
            DOWNSTROKE_S, RECOVERY_S, self.dt,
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
                        self.approach_starts[key], hover,
                    )
                    # NEW: full strength for the first 80% of the approach, fade to 0 at hover
                    T = approach_duration(downstroke_start - window_start)
                    progress = (elapsed - window_start) / T if T > 0 else 1.0
                    weight = float(np.clip((1.0 - progress) / 0.2, 0.0, 1.0))
                elif elapsed < beat_time:
                    reference = goto(elapsed - downstroke_start, DOWNSTROKE_S, hover, contact)
                elif elapsed < recovery_end:
                    reference = goto(elapsed - beat_time, RECOVERY_S, contact, hover)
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
            for entry in plan_log:
                self.get_logger().info(format_plan_entry(entry))
            self.get_logger().info(
                f'Playing {len(self.beat_line)} of {len(BEAT_LINE)} beats.'
            )

        now = self.get_clock().now()
        if self.plan is None and self.start_time is None and self.pubjoint.get_subscription_count():
            self.start_time = now
        if self.start_time is not None and self.beat_line:
            previous = {
                self.jointnames[i]: float(self.qc[i]) for i in self.active_indices
            }
            elapsed = (now - self.start_time).nanoseconds / 1e9
            targets, avoid = self.scheduled_targets(elapsed, previous)
            command = self.kinematics.move_tips(targets, previous, self.dt, avoid=avoid)
            for i in self.active_indices:
                self.qc[i] = command[self.jointnames[i]]

        message = JointState()
        message.header.stamp = now.to_msg()
        message.name = self.jointnames
        message.position = self.qc.tolist()
        self.pubjoint.publish(message)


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
