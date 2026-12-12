"""Whole-body kinematics: combines the primary task, secondary tasks, and sequencing.

    primary_task/    -> what the stick tip must do
    secondary_task/  -> what the spare (null-space) joints do
    sequencing/      -> drum targets and which arm plays each hit
"""
import xml.etree.ElementTree as ET

import numpy as np

from .KinematicChain import KinematicChain
from .primary_task.tip_position_primarytask import solve_tip_positions, tip_position_reference
from .secondary_task.comfortable_pose_secondarytask import (
    normal_pose_reference, normal_pose_secondarytask,
)
# from .secondary_task.drum_repulsion_secondarytask import (
#     drum_repulsion_secondarytask, tip_drum_push,
# )
from .secondary_task.self_repulsion_secondarytask import self_repulsion_secondarytask
from .sequencing.choose_arm_sequencing import choose_arm_sequencing

BASE_FRAME = 'pelvis'
TIP_FRAMES = ('left_drumstick_tip', 'right_drumstick_tip')


class DrummerKinematics:
    def __init__(self, robot_description: str, active_joints: tuple[str, ...]):
        self.robot_description = robot_description
        self.active_joints = active_joints
        self.joint_indices = {
            name: index for index, name in enumerate(self.active_joints)
        }
        # Setting up the kinematic chains for the left and right drumsticks.
        # The base frame is the pelvis, and the tip frames are the left and right drumstick tips.
        self.left_chain = self.make_chain(TIP_FRAMES[0])
        self.right_chain = self.make_chain(TIP_FRAMES[1])
        self.left_joints = [step.name for step in self.left_chain.chain]
        self.right_joints = [step.name for step in self.right_chain.chain]

        # Currently copied format from HW7 2 --> most likely wrong
        # (recheck when answers come out?)
        # lam: tip feedback gain. Raised from 10 to 20 (time constant 50 ms);
        # lam * dt = 0.2 stays well below the Euler stability edge of 1.
        self.lam = 20.0
        self.lam2 = 1.0
        self.c = 20.0
        # self.c_drum = 20.0   # null-space gain for pushing the stick body off drums
        # self.k_drum = 40.0   # tip push gain (1/s); must beat self.lam to bend the path
        self.gamma = 0.05
        self.max_tip_speed = 10.0

        # Chains used by the self-repulsion secondary task
        # self.arm_chains = {
        #     side: [self.make_chain(f'{side}_{part}') for part in
        #            ('elbow_link', 'wrist_yaw_link', 'drumstick', 'drumstick_tip')]
        #     for side in ('left', 'right')
        # }
        self.arm_chains = {
            side: [self.make_chain(f'{side}_{part}') for part in
                    ('shoulder_yaw_link', 'elbow_link', 'wrist_yaw_link', 'drumstick', 'drumstick_tip')]
            for side in ('left', 'right')
            }
        self.torso_chain = self.make_chain('torso_link')

        # Startup pose is the default normal posture until the node supplies its seated start.
        self.q_normal = normal_pose_reference(self.active_joints)

        # Joint limits from the URDF
        limits = {j.get('name'): j.find('limit')
                  for j in ET.fromstring(robot_description).findall('joint')}
        self.q_min = np.array([float(limits[n].get('lower')) for n in self.active_joints])
        self.q_max = np.array([float(limits[n].get('upper')) for n in self.active_joints])
        self.qdot_max = np.array([float(limits[n].get('velocity')) for n in self.active_joints])

    def set_normal_pose(self, joint_positions):
        """Set the preferred pose from a name-to-angle startup state."""
        self.q_normal = normal_pose_reference(self.active_joints, joint_positions)
        if self.q_normal.shape != (len(self.active_joints),):
            raise ValueError("normal pose must contain one angle per active joint")

    def make_chain(self, frame):
        return KinematicChain(
            None, BASE_FRAME, frame,
            robot_description=self.robot_description,
            joint_indices=self.joint_indices,
        )

    def move_tip(
        self,
        target_position: tuple[float, float, float],
        previous: dict[str, float],
        arm: str = 'right',
        dt: float = 0.01,
        target_velocity: tuple[float, float, float] | None = None,
    ) -> dict[str, float]:
        """Take one IK update along a tip reference (point + velocity) in the pelvis frame."""
        return self.move_tips({arm: (target_position, target_velocity)}, previous, dt)

    # def move_tips(self, targets, previous, dt=0.01):
    #     """Track all requested stick tips with one shared joint command."""
    #     q = np.array([previous[name] for name in self.active_joints])
    #     chains = {'left': self.left_chain, 'right': self.right_chain}
    #     jacobians, velocities = [], []
    #     for arm, (position, velocity) in targets.items():
    #         w, drum = avoid.get(arm, (0.0, None))
    #         if w > 0:
    #             p_tip = chains[arm].fkin(q)[0]
    #             velocity = (np.zeros(3) if velocity is None else velocity) \
    #                     + self.k_drum * tip_drum_push(p_tip, w, drum)
    #         if arm not in chains:
    #             raise ValueError("arm must be 'left' or 'right'")
    #         J, v = tip_position_reference(chains[arm], q, position, self.lam,
    #                                       self.max_tip_speed, velocity)
    #         jacobians.append(J)
    #         velocities.append(v)
    #     qdot1, J, Jinv = solve_tip_positions(
    #         np.vstack(jacobians), np.concatenate(velocities), self.gamma,
    #     )

    #     # Secondary task: avoid self-collision and stay near the startup pose in the null space
    #     tau = self_repulsion_secondarytask(self.arm_chains, self.torso_chain, q)
    #     qdot2 = self.c * tau + normal_pose_secondarytask(q, self.q_normal, self.lam2)
    #     N = np.eye(len(q)) - Jinv @ J
    #     qdot = qdot1 + N @ qdot2

    #     q = np.clip(q + dt * qdot, self.q_min, self.q_max)
    #     return dict(zip(self.active_joints, q.tolist()))

    def move_tips(self, targets, previous, dt=0.01, avoid=None):
        """Track all requested stick tips with one shared joint command.

        avoid: optional {arm: (weight, target_drum)}. weight is 0..1 and is only
        nonzero during the approach to hover. While it is nonzero, the stick
        avoids every drum except target_drum.
        """
        # NOTE: drum repulsion is commented out; `avoid` is accepted but ignored.
        # avoid = avoid or {}                                              # NEW
        q = np.array([previous[name] for name in self.active_joints])
        chains = {'left': self.left_chain, 'right': self.right_chain}
        jacobians, velocities = [], []
        for arm, (position, velocity) in targets.items():
            if arm not in chains:
                raise ValueError("arm must be 'left' or 'right'")

            # NEW: during the approach, bend the tip reference away from other drums
            # weight, drum = avoid.get(arm, (0.0, None))
            # if weight > 0:
            #     p_tip = chains[arm].fkin(q)[0]
            #     velocity = (np.zeros(3) if velocity is None else np.asarray(velocity, dtype=float)) \
            #                + self.k_drum * tip_drum_push(p_tip, weight, drum)

            J, v = tip_position_reference(chains[arm], q, position, self.lam,
                                          self.max_tip_speed, velocity)
            jacobians.append(J)
            velocities.append(v)
        qdot1, J, Jinv = solve_tip_positions(
            np.vstack(jacobians), np.concatenate(velocities), self.gamma,
        )

        # Secondary task: self repulsion + comfortable pose, projected into the null space
        # weights = {arm: w for arm, (w, _) in avoid.items()}              # NEW
        # skip = {arm: d for arm, (_, d) in avoid.items()}                 # NEW
        tau = self_repulsion_secondarytask(self.arm_chains, self.torso_chain, q)
        # tau_drum = drum_repulsion_secondarytask(self.arm_chains, q, weights, skip)  # NEW
        qdot2 = (self.c * tau
                 # + self.c_drum * tau_drum                                # NEW
                 + normal_pose_secondarytask(q, self.q_normal, self.lam2))
        N = np.eye(len(q)) - Jinv @ J
        qdot = qdot1 + N @ qdot2

        q = np.clip(q + dt * qdot, self.q_min, self.q_max)
        return dict(zip(self.active_joints, q.tolist()))

    def tip_position(self, previous: dict[str, float], arm: str) -> np.ndarray:
        """Current tip position of one arm, in the pelvis frame."""
        chain = self.left_chain if arm == 'left' else self.right_chain
        q = np.array([previous[name] for name in self.active_joints])
        return chain.fkin(q)[0]

    # Sequencing: arm choice
    def choose_arm(self, target_position, previous, dt=0.01, window=1.0):
        return choose_arm_sequencing(self, target_position, previous, dt, window)
