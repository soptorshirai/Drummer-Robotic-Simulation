"""Secondary task: pull the joints toward a comfortable, untwisted pose."""
import numpy as np


def comfortable_pose(active_joints, joint_indices):
    """Comfortable, untwisted pose -> look at handout."""
    q_goal = np.zeros(len(active_joints))
    for side, sign in (('left', 1), ('right', -1)):
        q_goal[joint_indices[f'{side}_shoulder_roll_joint']] = 0.35 * sign
        q_goal[joint_indices[f'{side}_elbow_joint']] = 0.30
    return q_goal


def comfortable_pose_secondarytask(q, q_goal, lam2):
    """Joint velocity that pulls q toward q_goal."""
    return lam2 * (q_goal - q)
