"""Primary task: drive one stick tip along a point/velocity reference in the pelvis frame."""
import numpy as np


def tip_position_primarytask(chain, q, target_position, lam, max_tip_speed, gamma,
                             target_velocity=None):
    """Return (qdot1, J, Jinv) for one damped least-squares step along the reference.

    v = v_d + lam (p_d - p): the feed-forward v_d moves the tip with the reference,
    and the feedback term corrects what is left over.
    Uses ALL active joints, so the waist (and idle arm columns, which are zero) are included.
    """
    pc, _, J, _ = chain.fkin(q)

    pd = np.asarray(target_position, dtype=float).reshape(3)
    vd = np.zeros(3) if target_velocity is None else np.asarray(target_velocity, dtype=float).reshape(3)
    v = vd + lam * (pd - pc)
    speed = np.linalg.norm(v)
    if speed > max_tip_speed:
        v *= max_tip_speed / speed

    # Damped inverse --> HW7 Problem 3
    Jinv = J.T @ np.linalg.inv(J @ J.T + gamma**2 * np.eye(3))
    qdot1 = Jinv @ v
    return qdot1, J, Jinv
