"""Choose which arm plays a target by simulating each arm's timed approach and scoring it."""
import numpy as np

from ..secondary_task.comfortable_pose_secondarytask import normal_pose_cost

from ..primary_task.approach_trajectory_primarytask import (
    approach_duration, approach_trajectory_primarytask,
)

# Arm choice cost: weights, and typical sizes that remove the units
W_DIST, W_EFFORT, W_COND, W_CROSS, W_NORMAL = 1.0, 1.0, 0.5, 1.0, 1.0
DIST_SCALE = 0.5
EFFORT_SCALE = 1.5
COND_SCALE = 10.0
CROSS_SCALE = 0.1         # meters of crossover that count as one unit of cost
NORMAL_SCALE = 0.5       # RMS joint deviation (rad) that counts as one unit
REACH_TOLERANCE = 0.015   # meters from hover when the approach ends


def crossover(kinematics, q):
    """How far (m) the right tip is to the left of the left tip. 0 when the arms are uncrossed."""
    y_left = kinematics.left_chain.fkin(q)[0][1]    # pelvis +Y points to the robot's left
    y_right = kinematics.right_chain.fkin(q)[0][1]
    return max(0.0, y_right - y_left)


def approach_cost(kinematics, targets, previous, dt, window, profile='cubic'):
    """Score one or two simultaneous approaches using a single robot state.

    Targets maps each active arm to its hover position. profile is the approach
    spline ('cubic' or 'quintic'), matching the node's. The cost is infinite
    if any tip ends outside the reach tolerance or any joint exceeds its speed limit.

    Returns (cost, terms, info, command):
      info:    {'error': largest final tip error (m), 'speed': peak |qdot| / limit}
      command: the simulated final joint state
    """
    chains = {'left': kinematics.left_chain, 'right': kinematics.right_chain}
    goals = {arm: np.asarray(position, dtype=float) for arm, position in targets.items()}
    command = previous.copy()
    q = np.array([command[name] for name in kinematics.active_joints])
    starts = {arm: chains[arm].fkin(q)[0] for arm in goals}
    distances = [np.linalg.norm(goals[arm] - starts[arm]) for arm in goals]
    distance = sum(distances)
    error = max(distances)
    effort, posture, worst_cond, worst_cross, worst_speed = 0.0, 0.0, 0.0, crossover(kinematics, q), 0.0

    steps = int(round(approach_duration(window) / dt))
    for k in range(steps):
        references = {
            arm: approach_trajectory_primarytask((k + 1) * dt, window, starts[arm], goal, profile)
            for arm, goal in goals.items()
        }
        command = kinematics.move_tips(references, command, dt)
        q_new = np.array([command[name] for name in kinematics.active_joints])
        effort += np.linalg.norm(q_new - q)              # total joint travel
        posture += 2.0 * normal_pose_cost(q_new, kinematics.q_normal) / len(q_new)
        worst_speed = max(worst_speed, np.max(np.abs(q_new - q) / dt / kinematics.qdot_max))
        q = q_new
        errors = []
        for arm, goal in goals.items():
            p, _, J, _ = chains[arm].fkin(q)
            worst_cond = max(worst_cond, np.linalg.cond(J))
            errors.append(np.linalg.norm(goal - p))
        worst_cross = max(worst_cross, crossover(kinematics, q))
        error = max(errors)

    terms = {
        'distance': W_DIST * distance / DIST_SCALE,
        'effort': W_EFFORT * effort / EFFORT_SCALE,
        'condition': W_COND * worst_cond / COND_SCALE,
        'crossover': W_CROSS * worst_cross / CROSS_SCALE,
        'normal': W_NORMAL * (posture / max(steps, 1)) / (NORMAL_SCALE ** 2),
    }
    feasible = bool(error <= REACH_TOLERANCE and worst_speed <= 1.0)
    cost = sum(terms.values()) if feasible else np.inf
    return cost, terms, {'error': error, 'speed': worst_speed}, command


def choose_arm_sequencing(kinematics, target_position, previous, dt=0.01, window=1.0,
                          profile='cubic'):
    """Return the cheapest arm that can reach the target within `window` seconds, or None."""
    results = {
        arm: approach_cost(kinematics, {arm: target_position}, previous, dt, window, profile)
        for arm in ('left', 'right')
    }
    best = min(results, key=lambda arm: results[arm][0])
    if not np.isfinite(results[best][0]):
        best = None
    return best, results
