"""Secondary task: push the arms away from each other and from the torso."""
import numpy as np

from ..utils_ros.TransformHelpers import crossmat

ARM_ARM_DISTANCE = 0.16    # meters
ARM_TORSO_DISTANCE = 0.21  # meters


def arm_points(arm_chains, q):
    """Points along one arm and stick, with their position Jacobians."""
    frames = [chain.fkin(q) for chain in arm_chains]
    points = []
    for (pa, _, Ja, _), (pb, _, Jb, _) in zip(frames, frames[1:]):
        for s in (0.0, 1/3, 2/3): # how far along a straight line you are from point pa to point pb
                                  # check 3 points along arm
                                  # 0. --> pa
            points.append(((1-s)*pa + s*pb, (1-s)*Ja + s*Jb))
    points.append((frames[-1][0], frames[-1][2]))
    return points


def torso_points(torso_chain, q):
    """Points up the torso. These move with the waist."""
    p, R, Jv, Jw = torso_chain.fkin(q)
    points = []
    for z in (0.07, 0.17, 0.27): # heights in meters above the torso link origin along z-axis
                                 # origin is (0.035 + 0.019) * 1.1 ≈ 0.06 above pelvis
        offset = R @ np.array([0.0, 0.0, z]) # rotate offset with torso
        points.append((p + offset, Jv - crossmat(offset) @ Jw))
    return points


def self_repulsion_secondarytask(arm_chains, torso_chain, q):
    """HW7 2(d), but with the arms and torso instead of a wall."""
    left = arm_points(arm_chains['left'], q)
    right = arm_points(arm_chains['right'], q)
    pairs = [(a, b, ARM_ARM_DISTANCE) for a in left for b in right]
    pairs += [(a, b, ARM_TORSO_DISTANCE) for a in left + right for b in torso_points(torso_chain, q)]

    tau = np.zeros(len(q))
    for (pa, Ja), (pb, Jb), D in pairs:
        diff = pa - pb
        dist = max(np.linalg.norm(diff), 1e-6)
        if dist < D:
            F = (D - dist) * diff / dist
            tau += (Ja - Jb).T @ F
    return tau
