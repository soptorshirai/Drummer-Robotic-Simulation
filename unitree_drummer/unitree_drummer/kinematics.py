"""Course project workspace for FK, Jacobians, IK, and strike planning."""
import numpy as np
from dataclasses import dataclass

from .KinematicChain import KinematicChain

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
        chain_joints = self.left_joints if arm == 'left' else self.right_joints
        # Keep only movable chain joints. Fixed joints have no Jacobian column.
        movable_chain_joints = [
            name for name in chain_joints if name in self.joint_indices
        ]
        columns = [self.joint_indices[name] for name in movable_chain_joints]

        # Compute the current tip position and position Jacobian.
        qc = np.array([previous[name] for name in self.active_joints])
        pc, _, Jv, _ = chain.fkin(qc)
        pc = np.asarray(pc).reshape(3)
        J = Jv[:, columns]

        # Proportional tip feedback with a damped least-squares IK update.
        pd = np.asarray(target_position, dtype=float).reshape(3)
        gain = 10.0
        damping = 0.05
        vd = gain * (pd - pc)
        inverse = J.T @ np.linalg.pinv(J @ J.T + damping**2 * np.eye(3))
        joint_velocities = inverse @ vd

        command = previous.copy()
        for name, velocity in zip(movable_chain_joints, joint_velocities):
            command[name] += dt * float(velocity)
        return command
