"""Assign an arm to every beat in time order using simulated approach costs."""
from itertools import groupby
from math import isfinite

from .choose_arm_sequencing import (
    REACH_TOLERANCE, approach_cost, choose_arm_sequencing,
)
from .drum_targets_sequencing import DRUM_TARGETS


def fallback_rank(result):
    """Rank a single-drum result, including best-effort infeasible candidates."""
    cost, terms, info, _ = result
    if isfinite(cost):
        return 0, cost

    # Preserve a usable fallback when no single arm passes the hard checks.
    soft_cost = sum(value for value in terms.values() if isfinite(value))
    error = info['error']
    speed = info['speed']
    if isfinite(error):
        soft_cost += 100.0 * error / REACH_TOLERANCE
    else:
        soft_cost = float('inf')
    if isfinite(speed):
        soft_cost += 100.0 * max(0.0, speed - 1.0)
    else:
        soft_cost = float('inf')
    return 1, soft_cost


def assign_arms_sequencing(kinematics, beats, start_command, downstroke_s, recovery_s, dt=0.01,
                           profile='cubic'):
    """Choose arms for each timestamp using simulated timed approaches.

    profile is the approach spline ('cubic' or 'quintic'), the same one the node plays.

    Returns (assigned, log):
      assigned: ((time, drum, arm), ...) for notes the planner will attempt
      log: one dict per input note; arm=None means that simultaneous note was
           skipped, and fallback=True means only one note in its timestamp group
           was selected because the pair was infeasible.
    """
    command = dict(start_command)
    previous_recovery_end = 0.0
    assigned, log = [], []
    for beat_time, group in groupby(beats, key=lambda beat: beat[0]):
        drums = [drum for _, drum in group]
        window = (beat_time - downstroke_s) - previous_recovery_end
        fallback = False
        fallback_feasible = True

        if len(drums) == 1:
            arm, results = choose_arm_sequencing(
                kinematics, DRUM_TARGETS[drums[0]].hover, command, dt=dt, window=window,
                profile=profile,
            )
            arms = (arm,)
            results_by_drum = (results,)
        else:
            first, second = (DRUM_TARGETS[drum].hover for drum in drums)
            paired_results = {
                arm: approach_cost(kinematics, {arm: first, other: second}, command, dt, window, profile)
                for arm, other in (('left', 'right'), ('right', 'left'))
            }
            best_pair = min(paired_results, key=lambda arm: paired_results[arm][0])
            other = 'right' if best_pair == 'left' else 'left'

            if isfinite(paired_results[best_pair][0]):
                arms = (best_pair, other)
                results_by_drum = (
                    paired_results,
                    {'left': paired_results['right'], 'right': paired_results['left']},
                )
            else:
                # The two-arm plan failed. Compare all four single-drum/arm options.
                fallback = True
                individual_results = tuple(
                    {
                        arm: approach_cost(
                            kinematics, {arm: DRUM_TARGETS[drum].hover},
                            command, dt, window, profile,
                        )
                        for arm in ('left', 'right')
                    }
                    for drum in drums
                )
                drum_index, arm = min(
                    ((i, arm) for i, results in enumerate(individual_results)
                     for arm in ('left', 'right')),
                    key=lambda candidate: fallback_rank(
                        individual_results[candidate[0]][candidate[1]]
                    ),
                )
                arms_list = [None] * len(drums)
                arms_list[drum_index] = arm
                arms = tuple(arms_list)
                results_by_drum = individual_results
                fallback_feasible = isfinite(individual_results[drum_index][arm][0])

        for drum, arm, results in zip(drums, arms, results_by_drum):
            log.append({
                'time': beat_time, 'drum': drum, 'arm': arm,
                'window': window, 'results': results,
                'paired': len(drums) == 2, 'fallback': fallback,
                'fallback_feasible': fallback_feasible,
            })

        selected_index = next((i for i, arm in enumerate(arms) if arm is not None), None)
        if selected_index is None:
            continue
        selected_arm = arms[selected_index]
        assigned.extend(
            (beat_time, drum, arm)
            for drum, arm in zip(drums, arms) if arm is not None
        )
        command = results_by_drum[selected_index][selected_arm][3]
        previous_recovery_end = beat_time + recovery_s
    return tuple(assigned), log
