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


class TrajectoryNode(Node):
    def __init__(self):
        super().__init__('drummer')
        description = self.declare_parameter('robot_description', '').value
        self.selected_drum = self.declare_parameter('drum', 'snare_head').value
        if self.selected_drum not in DRUM_TARGETS:
            raise ValueError(f'Unknown drum target {self.selected_drum!r}')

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
            f"Selected {self.selected_drum}. Moving the right stick toward its hover point."
        )

        #######Secondary task slop:

        self.lam = 20.0
        self.lam2 = 1.0
        self.c = 20.0
        self.gamma = 0.05

        # self.arm_chains = {
        #     side: [KinematicChain(
        #         None, BASE_FRAME, f'{side}_{part}',
        #         robot_description=self.robot_description, joint_indices=self.joint_indices,
        #     ) for part in ('elbow_link', 'wrist_yaw_link', 'drumstick', 'drumstick_tip')]
        #     for side in ('left', 'right')
        # }
        # self.arm_columns = [i for i, name in enumerate(self.active_joints)
        #                     if not name.startswith('waist_')]

        # # Comfortable, untwisted pose (handout 3.3)
        # self.q_goal = np.zeros(len(self.active_joints))
        # for side, sign in (('left', 1), ('right', -1)):
        #     self.q_goal[self.joint_indices[f'{side}_shoulder_roll_joint']] = 0.35 * sign
        #     self.q_goal[self.joint_indices[f'{side}_elbow_joint']] = 0.30

        # # Joint limits from the URDF
        # limits = {j.get('name'): j.find('limit')
        #         for j in ET.fromstring(robot_description).findall('joint')}
        # self.q_min = np.array([float(limits[n].get('lower')) for n in self.active_joints])
        # self.q_max = np.array([float(limits[n].get('upper')) for n in self.active_joints])
        # self.p_start = None

    def self_repulsion(self, q):
        """HW7 2(d), but with the arms and torso instead of a wall."""
        left, right = self.arm_points('left', q), self.arm_points('right', q)
        zero = np.zeros((3, len(q)))
        torso = [(np.array([0.0, 0.0, z]), zero) for z in (0.13, 0.23, 0.33)]
        pairs = [(a, b, 0.16) for a in left for b in right]
        pairs += [(a, b, 0.21) for a in left + right for b in torso]

        tau = np.zeros(len(q))
        for (pa, Ja), (pb, Jb), D in pairs:
            diff = pa - pb
            dist = max(np.linalg.norm(diff), 1e-6)
            if dist < D:
                F = (D - dist) * diff / dist
                tau += (Ja - Jb).T @ F
        return tau
    
    
    def update(self):
        now = self.get_clock().now()
        if self.start_time is None and self.pubjoint.get_subscription_count():
            self.start_time = now
        if self.start_time is not None:
            previous = {
                self.jointnames[i]: float(self.qc[i]) for i in self.active_indices
            }
            target = DRUM_TARGETS[self.selected_drum].hover
            command = self.kinematics.move_tip(
                target_position=target,
                previous=previous,
                arm='right',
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
