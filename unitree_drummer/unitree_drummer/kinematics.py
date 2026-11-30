"""Course project workspace for FK, Jacobians, IK, and strike planning."""
import xml.etree.ElementTree as ET

import numpy as np
from dataclasses import dataclass

from .KinematicChain import KinematicChain
from .TransformHelpers import crossmat

BASE_FRAME = 'pelvis'
TIP_FRAMES = ('left_drumstick_tip', 'right_drumstick_tip')


@dataclass(frozen=True)
class DrumTarget:
    contact: tuple[float, float, float]
    hover: tuple[float, float, float]

# Positions in pelvis coordinates (meters) for the default kit_z of -0.65 m.
# Hover is 5 cm along each head frame's +Z axis from contact.
DRUM_TARGETS = {
    'hi_hat_head': DrumTarget(
        contact=(0.46050, 0.74000, 0.23827),
        hover=(0.46539, 0.73950, 0.28803),
    ),
    'snare_head': DrumTarget(
        contact=(0.44550, 0.34500, 0.00000),
        hover=(0.44550, 0.34500, 0.05000),
    ),
    'ride_head': DrumTarget(
        contact=(0.77400, -0.67150, 0.36303),
        hover=(0.75446, -0.66113, 0.40787),
    ),
    'left_rack_tom_head': DrumTarget(
        contact=(0.85860, 0.14105, 0.21969),
        hover=(0.84533, 0.14985, 0.26709),
    ),
    'right_rack_tom_head': DrumTarget(
        contact=(0.85860, -0.19912, 0.22969),
        hover=(0.84533, -0.20792, 0.27709),
    ),
    'floor_tom_head': DrumTarget(
        contact=(0.62528, -0.59504, -0.06899),
        hover=(0.62528, -0.59504, -0.01899),
    ),
    'crash_head': DrumTarget(
        contact=(0.80800, 0.50850, 0.52389),
        hover=(0.78781, 0.49696, 0.56815),
    ),
}


class DrummerKinematics:
    def __init__(self, robot_description: str, active_joints: tuple[str, ...]):
        self.robot_description = robot_description
        self.active_joints = active_joints
        self.joint_indices = {
            name: index for index, name in enumerate(self.active_joints)
        }
        # Setting up the kinematic chains for the left and right drumsticks. 
        # The base frame is the pelvis, and the tip frames are the left and right drumstick tips. 
        self.left_chain = KinematicChain(
            None, BASE_FRAME, TIP_FRAMES[0],
            robot_description=self.robot_description, joint_indices=self.joint_indices,
        )
        self.right_chain = KinematicChain(
            None, BASE_FRAME, TIP_FRAMES[1],
            robot_description=self.robot_description, joint_indices=self.joint_indices,
        )
        self.left_joints = [step.name for step in self.left_chain.chain]
        self.right_joints = [step.name for step in self.right_chain.chain]

        ############secondary task 

        # Currently copied format from HW7 2 --> most likely wrong 
        # (recheck when answers come out?)
        self.lam = 10.0
        self.lam2 = 1.0
        self.c = 20.0
        self.gamma = 0.05
        self.max_tip_speed = 10.0

        # Arm choice cost: weights, and typical sizes that remove the units
        self.w_dist, self.w_effort, self.w_cond = 1.0, 1.0, 0.5
        self.dist_scale = 0.5     
        self.effort_scale = 1.5   
        self.cond_scale = 10.0
        self.reach_tolerance = 0.015  

        self.arm_chains = {
            side: [self.make_chain(f'{side}_{part}') for part in
                   ('elbow_link', 'wrist_yaw_link', 'drumstick', 'drumstick_tip')]
            for side in ('left', 'right')
        }
        self.torso_chain = self.make_chain('torso_link')

        # Comfortable, untwisted pose -> look at handout
        self.q_goal = np.zeros(len(self.active_joints))
        for side, sign in (('left', 1), ('right', -1)):
            self.q_goal[self.joint_indices[f'{side}_shoulder_roll_joint']] = 0.35 * sign
            self.q_goal[self.joint_indices[f'{side}_elbow_joint']] = 0.30

        # Joint limits from the URDF
        limits = {j.get('name'): j.find('limit')
                  for j in ET.fromstring(robot_description).findall('joint')}
        self.q_min = np.array([float(limits[n].get('lower')) for n in self.active_joints])
        self.q_max = np.array([float(limits[n].get('upper')) for n in self.active_joints])

    def make_chain(self, frame): #boywhatdahell
                return KinematicChain(
                    None, BASE_FRAME, frame,
                    robot_description=self.robot_description,
                    joint_indices=self.joint_indices,
                )

    def arm_points(self, side, q):
        """Points along one arm and stick, with their position Jacobians."""
        frames = [chain.fkin(q) for chain in self.arm_chains[side]]
        points = []
        for (pa, _, Ja, _), (pb, _, Jb, _) in zip(frames, frames[1:]):
            for s in (0.0, 1/3, 2/3): # how far along a straight line you are from point pa to point pb
                                      # check 3 points along arm
                                      # 0. --> pa
                points.append(((1-s)*pa + s*pb, (1-s)*Ja + s*Jb))
        points.append((frames[-1][0], frames[-1][2]))
        return points

    def torso_points(self, q):
        """Points up the torso. These move with the waist."""
        p, R, Jv, Jw = self.torso_chain.fkin(q)
        points = []
        for z in (0.07, 0.17, 0.27): # heights in meters above the torso link origin along z-axis
                                     # origin is (0.035 + 0.019) * 1.1 ≈ 0.06 above pelvis
            offset = R @ np.array([0.0, 0.0, z]) # rotate offset with torso
            points.append((p + offset, Jv - crossmat(offset) @ Jw))
        return points

    def self_repulsion(self, q):
        """HW7 2(d), but with the arms and torso instead of a wall."""
        left, right = self.arm_points('left', q), self.arm_points('right', q)
        pairs = [(a, b, 0.16) for a in left for b in right]
        pairs += [(a, b, 0.21) for a in left + right for b in self.torso_points(q)]

        tau = np.zeros(len(q))
        for (pa, Ja), (pb, Jb), D in pairs:
            diff = pa - pb
            dist = max(np.linalg.norm(diff), 1e-6)
            if dist < D:
                F = (D - dist) * diff / dist
                tau += (Ja - Jb).T @ F
        return tau
    
    
    def move_tip(
        self,
        target_position: tuple[float, float, float],
        previous: dict[str, float],
        arm: str = 'right',
        dt: float = 0.01,
    ) -> dict[str, float]:
        """Take one IK update toward a tip point expressed in the pelvis frame."""
        if arm not in ('left', 'right'):
            raise ValueError("arm must be 'left' or 'right'")

        chain = self.left_chain if arm == 'left' else self.right_chain
        # chain_joints = self.left_joints if arm == 'left' else self.right_joints
        # Keep only movable chain joints. Fixed joints have no Jacobian column.
        # movable_chain_joints = [
        #     name for name in chain_joints if name in self.joint_indices
        # ]
        # columns = [self.joint_indices[name] for name in movable_chain_joints]

        # # Compute the current tip position and position Jacobian.
        # qc = np.array([previous[name] for name in self.active_joints])
        # pc, _, Jv, _ = chain.fkin(qc)
        # pc = np.asarray(pc).reshape(3)
        # J = Jv[:, columns]

        # # Proportional tip feedback with a damped least-squares IK update.
        # pd = np.asarray(target_position, dtype=float).reshape(3)
        # gain = 10.0
        # damping = 0.05
        # vd = gain * (pd - pc)
        # inverse = J.T @ np.linalg.pinv(J @ J.T + damping**2 * np.eye(3))
        # joint_velocities = inverse @ vd

        # command = previous.copy()
        # for name, velocity in zip(movable_chain_joints, joint_velocities):
        #     command[name] += dt * float(velocity)
        # return command

        # Primary task: use ALL active joints, so the idle arm can move too.
        q = np.array([previous[name] for name in self.active_joints])
        pc, _, J, _ = chain.fkin(q)

        pd = np.asarray(target_position, dtype=float).reshape(3)
        v = self.lam * (pd - pc)
        speed = np.linalg.norm(v)
        if speed > self.max_tip_speed:
            v *= self.max_tip_speed / speed

        # Damped inverse --> HW7 Problem 3
        Jinv = J.T @ np.linalg.inv(J @ J.T + self.gamma**2 * np.eye(3))
        qdot1 = Jinv @ v

        # Secondary task: repulsion + comfortable pose
        tau = self.self_repulsion(q)
        qdot2 = self.c * tau + self.lam2 * (self.q_goal - q)
        N = np.eye(len(q)) - Jinv @ J
        qdot = qdot1 + N @ qdot2

        q = np.clip(q + dt * qdot, self.q_min, self.q_max)
        return dict(zip(self.active_joints, q.tolist()))

    def arm_cost(self, target_position, previous, arm, dt=0.01, max_time=2.0): 
        """Simulate one arm's move and return its cost."""
        chain = self.left_chain if arm == 'left' else self.right_chain
        pd = np.asarray(target_position, dtype=float)
        command = previous.copy()
        q = np.array([command[name] for name in self.active_joints])
        distance = np.linalg.norm(pd - chain.fkin(q)[0])
        effort, worst_cond = 0.0, 0.0

        for _ in range(int(round(max_time / dt))):
            command = self.move_tip(target_position, command, arm, dt)
            q_new = np.array([command[name] for name in self.active_joints])
            effort += np.linalg.norm(q_new - q)              # total joint travel
            q = q_new
            p, _, J, _ = chain.fkin(q)
            worst_cond = max(worst_cond, np.linalg.cond(J))  # HW7 Problem 1
            error = np.linalg.norm(pd - p)
            if error < 0.005:
                break

        terms = {
            'distance': self.w_dist * distance / self.dist_scale,
            'effort': self.w_effort * effort / self.effort_scale,
            'condition': self.w_cond * worst_cond / self.cond_scale,
        }
        reachable = bool(error <= self.reach_tolerance)
        cost = sum(terms.values()) if reachable else np.inf
        return cost, terms, error

    def choose_arm(self, target_position, previous):
        """Return the cheapest arm that can reach the target, or None."""
        results = {arm: self.arm_cost(target_position, previous, arm)
                   for arm in ('left', 'right')}
        best = min(results, key=lambda arm: results[arm][0])
        if not np.isfinite(results[best][0]):
            best = None
        return best, results
