"""Publish an RViz-only G1 joint state on a regular ROS timer."""

from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

from .kinematics import DRUM_TARGETS, DrummerKinematics


# Example beat line: alternate between two nearby drums once per second.
# Times are seconds after playback starts.
BEAT_LINE = (
    (1.0, 'crash_head', 'left'),
    (2.0, 'floor_tom_head', 'left'),
    (2.5, 'snare_head', 'right'),
    (4.0, 'floor_tom_head', 'left'),
    (5.0, 'floor_tom_head', 'right'),
)


class TrajectoryNode(Node):
    def __init__(self):
        super().__init__('drummer')
        description = self.declare_parameter('robot_description', '').value
        self.beat_line = BEAT_LINE
        for _, drum, arm in self.beat_line:
            if drum not in DRUM_TARGETS:
                raise ValueError(f'Unknown drum target {drum!r}')
            if arm not in ('left', 'right'):
                raise ValueError(f'Unknown arm {arm!r}')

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
            f"Loaded {len(self.beat_line)} example beats at one-second intervals."
        )

    def update(self):
        now = self.get_clock().now()
        if self.start_time is None and self.pubjoint.get_subscription_count():
            self.start_time = now
        if self.start_time is not None:
            previous = {
                self.jointnames[i]: float(self.qc[i]) for i in self.active_indices
            }
            elapsed = (now - self.start_time).nanoseconds / 1e9
            active_beat = self.beat_line[0]
            for beat in self.beat_line:
                if beat[0] > elapsed:
                    break
                active_beat = beat

            _, drum, arm = active_beat
            target = DRUM_TARGETS[drum].hover
            command = self.kinematics.move_tip(
                target_position=target,
                previous=previous,
                arm=arm,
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
