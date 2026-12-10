"""Schedule drum hits requested live (from the keyboard UI) onto the running beat line."""
import numpy as np

from .drum_targets_sequencing import DRUM_TARGETS

APPROACH_SPEED = 1.5   # m/s: average tip speed used to size the approach time
MIN_APPROACH_S = 0.10  # even a repeat hit on the same drum gets this much time
MAX_QUEUE_S = 1.5      # refuse a hit that would land later than this after the key press

# Arm-choice weights, matching the typical sizes in choose_arm_sequencing
DIST_SCALE = 0.5       # meters of travel that count as one unit of cost
CROSS_SCALE = 0.1      # meters of arm crossover that count as one unit of cost


def choose_live_arm(kinematics, drum, previous, planned_tips=None):
    """Pick the arm whose tip is closest to the drum's hover point, avoiding crossed arms.

    A quick geometric version of choose_arm_sequencing: the full simulated
    cost is too slow to run inside a key-press callback.
    planned_tips overrides the current tip of an arm that still has a queued hit
    (it will be at that drum's hover when this hit's approach starts).
    Returns (arm, distance from that arm's tip to hover).
    """
    hover = np.asarray(DRUM_TARGETS[drum].hover, dtype=float)
    tips = {arm: kinematics.tip_position(previous, arm) for arm in ('left', 'right')}
    tips.update({arm: np.asarray(p, dtype=float) for arm, p in (planned_tips or {}).items()})
    costs = {}
    for arm, other in (('left', 'right'), ('right', 'left')):
        # pelvis +Y is the robot's left: crossed when the right tip is left of the left tip
        y_left, y_right = (hover[1], tips[other][1]) if arm == 'left' else (tips[other][1], hover[1])
        cross = max(0.0, y_right - y_left)
        costs[arm] = np.linalg.norm(hover - tips[arm]) / DIST_SCALE + cross / CROSS_SCALE
    arm = min(costs, key=costs.get)
    return arm, float(np.linalg.norm(hover - tips[arm]))


def schedule_live_hit(kinematics, drum, previous, now, last_recovery_end, downstroke_s,
                      planned_tips=None):
    """Choose an arm and a hit time for a drum requested at time `now` (node seconds).

    The approach starts at `now`, or when the previous hit's recovery ends if
    that is later, and lasts long enough to travel at APPROACH_SPEED.
    Returns (beat_time, arm, window_start), or None if the queue is too long.
    """
    if drum not in DRUM_TARGETS:
        raise ValueError(f'Unknown drum target {drum!r}')
    arm, distance = choose_live_arm(kinematics, drum, previous, planned_tips)
    window_start = max(now, last_recovery_end)
    approach_s = max(MIN_APPROACH_S, distance / APPROACH_SPEED)
    beat_time = window_start + approach_s + downstroke_s
    if beat_time - now > MAX_QUEUE_S:
        return None
    return beat_time, arm, window_start


def schedule_live_pattern(kinematics, pattern, previous, now, last_recovery_end,
                          downstroke_s, recovery_s, planned_tips=None):
    """Schedule a short fixed rhythm, e.g. ba dum tss, as live hits.

    pattern is ((drum, offset_s), ...) with offsets from the first hit. The first
    hit is placed like a normal live hit; the rest keep their exact offsets.
    Returns [(beat_time, drum, arm, window_start), ...], or None if the queue is too long.
    """
    first_drum, first_offset = pattern[0]
    first = schedule_live_hit(kinematics, first_drum, previous, now, last_recovery_end,
                              downstroke_s, planned_tips)
    if first is None:
        return None
    start = first[0] - first_offset
    hits = [(first[0], first_drum, first[1], first[2])]
    tips = dict(planned_tips or {}, **{first[1]: DRUM_TARGETS[first_drum].hover})
    for drum, offset_s in pattern[1:]:
        arm, _ = choose_live_arm(kinematics, drum, previous, tips)
        hits.append((start + offset_s, drum, arm, hits[-1][0] + recovery_s))
        tips[arm] = DRUM_TARGETS[drum].hover
    return hits
