"""Publish an RViz-only G1 joint state on a regular ROS timer."""

from concurrent.futures import ThreadPoolExecutor
from math import isfinite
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
from ..primary_task.approach_trajectory_primarytask import approach_trajectory_primarytask


DOWNSTROKE_S = 0.15
RECOVERY_S = 0.20

# Example beat line: (time, drum). The arm for each beat is chosen at startup.
# Times are seconds after playback starts. Half the tempo of the first version
# (gaps 0.5/1.0/0.5/1.5 s -> 1.0/2.0/1.0/3.0 s), so every approach window is >= 0.65 s.
BEAT_LINE = (
    (5.0, 'crash_head'),
    (6.0, 'floor_tom_head'),
    (8.0, 'snare_head'),
    (9.0, 'floor_tom_head'),
    (12.0, 'floor_tom_head'),
)


class TrajectoryNode(Node):
    def __init__(self, planner):
        super().__init__('drummer')
        description = self.declare_parameter('robot_description', '').value
        previous_recovery_end = 0.0
        for beat_time, drum in BEAT_LINE:
            if drum not in DRUM_TARGETS:
                raise ValueError(f'Unknown drum target {drum!r}')
            if not isfinite(beat_time) or beat_time - DOWNSTROKE_S < previous_recovery_end:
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

        # Publish the seated pose while the planner works from a separate command.
        self.pubjoint = self.create_publisher(JointState, 'joint_states', 10)
        self.start_time = None
        self.approach_starts = {}  # beat index -> tip position when its approach window opened
        self.beat_line = ()
        start = {self.jointnames[i]: float(self.q0[i]) for i in self.active_indices}
        self.get_logger().info(f'Planning arms for {len(BEAT_LINE)} beats...')
        self.plan = planner.submit(
            assign_arms_sequencing, self.kinematics, BEAT_LINE, start,
            DOWNSTROKE_S, RECOVERY_S, self.dt,
        )
        self.timer = self.create_timer(self.dt, self.update)

    def scheduled_target(self, elapsed, previous):
        """Return (arm, tip position, tip velocity) for elapsed playback seconds.

        previous holds the current active joint positions. The approach to each beat
        starts from wherever that arm's tip is when its window opens.
        """
        window_start = 0.0
        last = None
        # Iterate through the beat line to find the current target based on elapsed time.
        for index, (beat_time, drum, arm) in enumerate(self.beat_line):
            drum_target = DRUM_TARGETS[drum]
            hover = np.asarray(drum_target.hover, dtype=float)
            contact = np.asarray(drum_target.contact, dtype=float)
            downstroke_start = beat_time - DOWNSTROKE_S

            # Timed approach to hover, starting from the tip's position when the window opened
            if elapsed < downstroke_start:
                if index not in self.approach_starts:
                    self.approach_starts[index] = self.kinematics.tip_position(previous, arm)
                position, velocity = approach_trajectory_primarytask(
                    elapsed - window_start, downstroke_start - window_start,
                    self.approach_starts[index], hover,
                )
                return arm, position, velocity

            # Downstroke: hover -> contact
            if elapsed < beat_time:
                position, velocity = goto(elapsed - downstroke_start, DOWNSTROKE_S, hover, contact)
                return arm, position, velocity

            # Recovery: contact -> hover
            recovery_end = beat_time + RECOVERY_S
            if elapsed < recovery_end:
                position, velocity = goto(elapsed - beat_time, RECOVERY_S, contact, hover)
                return arm, position, velocity

            window_start = recovery_end
            last = (arm, hover)

        # After the last beat, hold the last hover.
        return last[0], last[1], np.zeros(3)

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
            active_arm, target, target_velocity = self.scheduled_target(elapsed, previous)

            command = self.kinematics.move_tip(
                target_position=target,
                previous=previous,
                arm=active_arm,
                dt=self.dt,
                target_velocity=target_velocity,
            )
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
