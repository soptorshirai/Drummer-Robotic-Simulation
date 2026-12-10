import numpy as np
from .self_repulsion_secondarytask import arm_points
from ..sequencing.drum_targets_sequencing import DRUM_TARGETS, drum_disc

STICK_MARGIN = 0.04   # meters of clearance where the push starts

def disc_push(p, c, n, R, margin):
    """Push vector away from a drum head (a flat disc), or None if far enough."""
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
                    tau += w * J.T @ F
    return tau

def tip_drum_push(p_tip, w, skip):
    """Velocity added to the tip reference during approach."""
    v = np.zeros(3)
    for name in DRUM_TARGETS:
        if name != skip:
            F = disc_push(p_tip, *drum_disc(name), STICK_MARGIN)
            if F is not None:
                v += F
    return w * v