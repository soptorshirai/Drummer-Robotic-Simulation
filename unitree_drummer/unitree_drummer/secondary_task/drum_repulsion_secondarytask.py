import numpy as np
from .self_repulsion_secondarytask import arm_points
from ..sequencing.drum_targets_sequencing import DRUM_TARGETS, drum_disc

STICK_MARGIN = 0.04   # meters of clearance where the push starts

def disc_push(p, c, n, R, margin):
    """Push vector away from a drum head (a flat disc), or None if far enough."""
    # For disc center c, unit normal n and radius R, decompose p-c into
    # height h = (p-c).n and in-plane radial vector r_vec = (p-c) - h*n.
    # The closest point is c + r_vec inside the radius, otherwise the rim
    # point c + R*r_vec/||r_vec||. With d = ||p-closest||, the virtual push is
    # F = max(0, margin-d) * (p-closest)/d (None represents zero push).
    # This pushes away from either side of the disc, not always upward.
    # The distance floor avoids division by zero; exact contact still has
    # zero direction and therefore zero push in this formula.
    v = p - c
    h = v @ n                          # height above the head plane
    radial = v - h * n
    r = np.linalg.norm(radial)
    closest = c + (radial if r <= R else R * radial / r)
    diff = p - closest
    dist = max(np.linalg.norm(diff), 1e-6)
    if dist >= margin:
        return None
    return (margin - dist) * diff / dist

def drum_repulsion_secondarytask(arm_chains, q, weights, skip):
    """Null-space push on the stick body. weights[arm] is 0..1, skip[arm] is the target drum."""
    tau = np.zeros(len(q))
    for arm, w in weights.items():
        if w <= 0:
            continue
        stick = arm_points(arm_chains[arm][-2:], q)    # drumstick -> tip segment only
        for p, J in stick[:-1]:                        # body points; the tip is handled in the primary task
            for name in DRUM_TARGETS:
                if name == skip[arm]:
                    continue
                F = disc_push(p, *drum_disc(name), STICK_MARGIN)
                if F is not None:
                    # Stationary drum: relative Jacobian is just J.
                    # tau += w * J.T @ F maps the Cartesian push to a joint
                    # motion preference; move_tips adds gain and projection.
                    tau += w * J.T @ F
    return tau

def tip_drum_push(p_tip, w, skip):
    """Velocity added to the tip reference during approach."""
    # Return w * sum(F) over non-target drums. Unlike body repulsion, this
    # directly modifies the tip task: move_tips uses
    # v_ref = v_desired + lam*(p_desired-p_tip) + k_drum*w*sum(F).
    # The approach weight w fades to zero near hover.
    v = np.zeros(3)
    for name in DRUM_TARGETS:
        if name != skip:
            F = disc_push(p_tip, *drum_disc(name), STICK_MARGIN)
            if F is not None:
                v += F
    return w * v
