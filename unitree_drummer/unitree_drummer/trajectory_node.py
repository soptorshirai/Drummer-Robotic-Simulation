"""Publish an RViz-only G1 joint state on a regular ROS timer."""

from math import isfinite
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

from .TrajectoryUtils import goto
from .kinematics import DRUM_TARGETS, DrummerKinematics


DOWNSTROKE_S = 0.15
RECOVERY_S = 0.20

# Example beat line.
# Times are seconds after playback starts.
BEAT_LINE = (
    (5.0, 'crash_head', 'left'),
    (5.5, 'floor_tom_head', 'left'),
    (6.5, 'snare_head', 'right'),
    (7.0, 'floor_tom_head', 'left'),
    (8.5, 'floor_tom_head', 'right'),
)


class TrajectoryNode(Node):
    def __init__(self):
        super().__init__('drummer')
        description = self.declare_parameter('robot_description', '').value
        self.beat_line = BEAT_LINE
        previous_recovery_end = 0.0
        for beat_time, drum, arm in self.beat_line:
            if drum not in DRUM_TARGETS:
                raise ValueError(f'Unknown drum target {drum!r}')
            if arm not in ('left', 'right'):
                raise ValueError(f'Unknown arm {arm!r}')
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

        # Set up the joint-state publisher and the 100 Hz timer.
        self.pubjoint = self.create_publisher(JointState, 'joint_states', 10)
        self.dt = 0.01
        self.start_time = None
        self.timer = self.create_timer(self.dt, self.update)
        self.get_logger().info(
            f'Loaded {len(self.beat_line)} example beats.'
        )

    def scheduled_target(self, elapsed):
        """Return the selected arm and tip position for elapsed playback seconds."""
        previous_hover = None
        previous_arm = None
        previous_recovery_end = 0.0
        # Iterate through the beat line to find the current target based on elapsed time.
        for beat_time, drum, arm in self.beat_line:
            drum_target = DRUM_TARGETS[drum]

            # Go to hover position
            hover = np.asarray(drum_target.hover, dtype=float)
            downstroke_start = beat_time - DOWNSTROKE_S
            if elapsed < downstroke_start:
                if arm == previous_arm:
                    hover, _ = goto(
                        elapsed - previous_recovery_end,
                        downstroke_start - previous_recovery_end,
                        previous_hover,
                        hover,
                    )
                return arm, hover

            # Go to downstroke position
            contact = np.asarray(drum_target.contact, dtype=float)
            if elapsed < beat_time:
                position, _ = goto(
                    DOWNSTROKE_S - (beat_time - elapsed), DOWNSTROKE_S, hover, contact
                )
                return arm, position

            # Go to recovery position (hover)
            recovery_end = beat_time + RECOVERY_S
            if elapsed < recovery_end:
                position, _ = goto(elapsed - beat_time, RECOVERY_S, contact, hover)
                return arm, position

            # Update previous values for the next iteration
            previous_hover = hover
            previous_arm = arm
            previous_recovery_end = recovery_end

        return previous_arm, previous_hover

    def update(self):
        now = self.get_clock().now()
        if self.start_time is None and self.pubjoint.get_subscription_count():
            self.start_time = now
        if self.start_time is not None and self.beat_line:
            previous = {
                self.jointnames[i]: float(self.qc[i]) for i in self.active_indices
            }
            elapsed = (now - self.start_time).nanoseconds / 1e9
            active_arm, target = self.scheduled_target(elapsed)

            command = self.kinematics.move_tip(
                target_position=target,
                previous=previous,
                arm=active_arm,
                dt=self.dt,
            )
            for i in self.active_indices:
                self.qc[i] = command[self.jointnames[i]]

        message = JointState()
        message.header.stamp = now.to_msg()
        message.name = self.jointnames
        message.position = self.qc.tolist()
        self.pubjoint.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TrajectoryNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
