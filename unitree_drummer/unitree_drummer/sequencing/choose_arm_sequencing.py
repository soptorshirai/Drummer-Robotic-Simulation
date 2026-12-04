"""Choose which arm plays a target by simulating each arm's timed approach and scoring it."""
import numpy as np

from ..primary_task.approach_trajectory_primarytask import (
    approach_duration, approach_trajectory_primarytask,
)

# Arm choice cost: weights, and typical sizes that remove the units
W_DIST, W_EFFORT, W_COND, W_CROSS = 1.0, 1.0, 0.5, 1.0
DIST_SCALE = 0.5
EFFORT_SCALE = 1.5
COND_SCALE = 10.0
CROSS_SCALE = 0.1         # meters of crossover that count as one unit of cost
REACH_TOLERANCE = 0.015   # meters from hover when the approach ends


def crossover(kinematics, q):
    """How far (m) the right tip is to the left of the left tip. 0 when the arms are uncrossed."""
    y_left = kinematics.left_chain.fkin(q)[0][1]    # pelvis +Y points to the robot's left
    y_right = kinematics.right_chain.fkin(q)[0][1]
    return max(0.0, y_right - y_left)


def arm_cost(kinematics, target_position, previous, arm, dt=0.01, window=1.0):
    """Simulate one arm's timed approach to target_position and return its cost.

    The tip follows the same spline the playback uses (approach_trajectory_primarytask)
    over the free time `window`. The arm is ruled out (cost inf) if the tip ends more than
    REACH_TOLERANCE from the target, or if any joint exceeds its URDF velocity limit.

    Returns (cost, terms, info, command):
      info:    {'error': final tip error (m), 'speed': peak |qdot| / limit (1.0 = at the limit)}
      command: the simulated final joint state
    """
    chain = kinematics.left_chain if arm == 'left' else kinematics.right_chain
    pd = np.asarray(target_position, dtype=float)
    command = previous.copy()
    q = np.array([command[name] for name in kinematics.active_joints])
    p_start = chain.fkin(q)[0]
    distance = np.linalg.norm(pd - p_start)
    error = distance
    effort, worst_cond, worst_cross, worst_speed = 0.0, 0.0, crossover(kinematics, q), 0.0

    steps = int(round(approach_duration(window) / dt))
    for k in range(steps):
        p_ref, v_ref = approach_trajectory_primarytask((k + 1) * dt, window, p_start, pd)
        command = kinematics.move_tip(p_ref, command, arm, dt, target_velocity=v_ref)
        q_new = np.array([command[name] for name in kinematics.active_joints])
        effort += np.linalg.norm(q_new - q)              # total joint travel
        worst_speed = max(worst_speed, np.max(np.abs(q_new - q) / dt / kinematics.qdot_max))
        q = q_new
        p, _, J, _ = chain.fkin(q)
        worst_cond = max(worst_cond, np.linalg.cond(J))  # HW7 Problem 1
        worst_cross = max(worst_cross, crossover(kinematics, q))
        error = np.linalg.norm(pd - p)

    terms = {
        'distance': W_DIST * distance / DIST_SCALE,
        'effort': W_EFFORT * effort / EFFORT_SCALE,
        'condition': W_COND * worst_cond / COND_SCALE,
        'crossover': W_CROSS * worst_cross / CROSS_SCALE,
    }
    feasible = bool(error <= REACH_TOLERANCE and worst_speed <= 1.0)
    cost = sum(terms.values()) if feasible else np.inf
    return cost, terms, {'error': error, 'speed': worst_speed}, command


def choose_arm_sequencing(kinematics, target_position, previous, dt=0.01, window=1.0):
    """Return the cheapest arm that can reach the target within `window` seconds, or None."""
    results = {arm: arm_cost(kinematics, target_position, previous, arm, dt, window)
               for arm in ('left', 'right')}
    best = min(results, key=lambda arm: results[arm][0])
    if not np.isfinite(results[best][0]):
        best = None
    return best, results
