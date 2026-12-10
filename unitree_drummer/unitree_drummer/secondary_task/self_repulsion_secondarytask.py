"""Secondary task: push the arms away from each other and from the torso."""
import numpy as np

from ..utils_ros.TransformHelpers import crossmat

ARM_ARM_DISTANCE = 0.16    # meters
ARM_TORSO_DISTANCE = 0.21  # meters
TORSO_MARGIN = 0.03       # meters of clearance where the push starts
# Axis-aligned torso-link mesh bounds (meters), measured from torso_link origin.
TORSO_LO = np.array([-0.067, -0.108, -0.010])
TORSO_HI = np.array([0.084, 0.108, 0.300])
ARM_RADIUS = 0.045        # approximate radius of the arm links, in meters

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


# def self_repulsion_secondarytask(arm_chains, torso_chain, q):
#     """HW7 2(d), but with the arms and torso instead of a wall."""
#     left = arm_points(arm_chains['left'], q)
#     right = arm_points(arm_chains['right'], q)
#     pairs = [(a, b, ARM_ARM_DISTANCE) for a in left for b in right]
#     pairs += [(a, b, ARM_TORSO_DISTANCE) for a in left + right for b in torso_points(torso_chain, q)]

#     tau = np.zeros(len(q))
#     for (pa, Ja), (pb, Jb), D in pairs:
#         diff = pa - pb
#         dist = max(np.linalg.norm(diff), 1e-6)
#         if dist < D:
#             F = (D - dist) * diff / dist
#             tau += (Ja - Jb).T @ F
#     return tau

def torso_clearance(torso_frame, pa):
    """Signed distance from pa to the torso box, the outward normal,
    and the Jacobian of the closest point on the torso."""
    pt, R, Jv, Jw = torso_frame
    local = R.T @ (pa - pt)                      # point in the torso frame
    closest = np.clip(local, TORSO_LO, TORSO_HI)
    diff = local - closest
    dist = np.linalg.norm(diff)
    if dist > 1e-9:
        normal = diff / dist
    else:                                        # inside: exit through the nearest face
        gaps = np.concatenate([local - TORSO_LO, TORSO_HI - local])
        i = int(np.argmin(gaps))
        normal = np.zeros(3)
        normal[i % 3] = -1.0 if i < 3 else 1.0
        dist = -gaps[i]
    offset = R @ closest
    # For a point attached to the torso: v_point = v_torso + omega x offset.
    # Thus Jc = Jv - [offset]_x Jw, where [offset]_x v = offset x v.
    Jc = Jv - crossmat(offset) @ Jw              # same trick as the old torso_points
    return dist, R @ normal, Jc


def self_repulsion_secondarytask(arm_chains, torso_chain, q):
    left = arm_points(arm_chains['left'], q)
    right = arm_points(arm_chains['right'], q)

    tau = np.zeros(len(q))
    # Arm vs arm: d = ||pa - pb||, n = (pa - pb)/d, D = ARM_ARM_DISTANCE.
    # The virtual push is F = max(0, D - d) * n: zero outside the margin,
    # increasing linearly inward. Away from d=0, this is the negative gradient
    # of the proximity penalty U = 0.5 * max(0, D - d)**2.
    # Relative velocity is (Ja - Jb) @ qdot, so map each push to joint space
    # with tau += (Ja - Jb).T @ F. These are motion preferences, not motor
    # torques; move_tips applies gains and the damped null-space mapping.
    # The distance floor prevents division by zero but gives no escape
    # direction when the two points coincide exactly (diff == 0).
    for (pa, Ja) in left:
        for (pb, Jb) in right:
            diff = pa - pb
            dist = max(np.linalg.norm(diff), 1e-6)
            if dist < ARM_ARM_DISTANCE:
                tau += (Ja - Jb).T @ ((ARM_ARM_DISTANCE - dist) * diff / dist)

    # Arm vs torso: clearance = signed_distance_to_box - ARM_RADIUS.
    # F = max(0, TORSO_MARGIN - clearance) * outward_normal.
    # Negative signed distance means inside the box; torso_clearance chooses
    # the nearest exit face. Since the torso also moves, use the relative
    # Jacobian: tau += (Ja - Jc).T @ F, not just Ja.T @ F.
    torso_frame = torso_chain.fkin(q)
    for pa, Ja in left + right:
        dist, n, Jc = torso_clearance(torso_frame, pa)
        clearance = dist - ARM_RADIUS
        if clearance < TORSO_MARGIN:
            tau += (Ja - Jc).T @ ((TORSO_MARGIN - clearance) * n)
    return tau
