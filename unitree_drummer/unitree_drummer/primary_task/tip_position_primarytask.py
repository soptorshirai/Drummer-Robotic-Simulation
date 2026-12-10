"""Primary task: drive one stick tip along a point/velocity reference in the pelvis frame."""
import numpy as np


def tip_position_primarytask(chain, q, target_position, lam, max_tip_speed, gamma,
                             target_velocity=None):
    """Return (qdot1, J, Jinv) for one damped least-squares step along the reference.

    v = v_d + lam (p_d - p): the feed-forward v_d moves the tip with the reference,
    and the feedback term corrects what is left over.
    Uses ALL active joints, so the waist (and idle arm columns, which are zero) are included.
    """
    J, v = tip_position_reference(chain, q, target_position, lam, max_tip_speed, target_velocity)
    return solve_tip_positions(J, v, gamma)


def tip_position_reference(chain, q, target_position, lam, max_tip_speed, target_velocity):
    pc, _, J, _ = chain.fkin(q)

    pd = np.asarray(target_position, dtype=float).reshape(3)
    vd = np.zeros(3) if target_velocity is None else np.asarray(target_velocity, dtype=float).reshape(3)
    v = vd + lam * (pd - pc)
    speed = np.linalg.norm(v)
    if speed > max_tip_speed:
        v *= max_tip_speed / speed

    return J, v


def solve_tip_positions(J, v, gamma):
    Jinv = np.linalg.solve(J @ J.T + gamma**2 * np.eye(J.shape[0]), J).T
    qdot1 = Jinv @ v
    return qdot1, J, Jinv
