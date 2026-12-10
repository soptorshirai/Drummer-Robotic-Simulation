"""Secondary task: favor the robot's normal joint pose."""
import numpy as np


def normal_pose_reference(active_joints, initial_positions=None):
    """Return the preferred joint pose, copied from startup when provided."""
    if initial_positions is None:
        return np.zeros(len(active_joints), dtype=float)
    return np.asarray([initial_positions[name] for name in active_joints], dtype=float)


def normal_pose_secondarytask(q, q_reference, lam2):
    """Velocity toward the normal pose; this is -gradient of squared distance."""
    return lam2 * (q_reference - q)


def normal_pose_cost(q, q_reference):
    """Squared joint-space distance from the normal pose (radians squared)."""
    error = np.asarray(q, dtype=float) - np.asarray(q_reference, dtype=float)
    return 0.5 * float(error @ error)