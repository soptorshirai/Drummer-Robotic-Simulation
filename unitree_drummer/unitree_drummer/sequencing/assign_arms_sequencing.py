"""Assign an arm to every beat, in time order, using the simulated arm cost."""
from itertools import groupby
from math import isfinite

from .choose_arm_sequencing import approach_cost, choose_arm_sequencing
from .drum_targets_sequencing import DRUM_TARGETS


def assign_arms_sequencing(kinematics, beats, start_command, downstroke_s, recovery_s, dt=0.01):
    """Choose arms for each timestamp using simulated approach costs.

    Returns (assigned, log):
      assigned: ((time, drum, arm), ...) for the beats that will be played
      log:      one dict per input beat with the chosen arm (None = skipped),
                the free time (window), and each arm's (cost, terms, info, command)
    """
    command = dict(start_command)
    previous_recovery_end = 0.0
    assigned, log = [], []
    for beat_time, group in groupby(beats, key=lambda beat: beat[0]):
        drums = [drum for _, drum in group]
        window = (beat_time - downstroke_s) - previous_recovery_end
        if len(drums) == 1:
            arm, results = choose_arm_sequencing(
                kinematics, DRUM_TARGETS[drums[0]].hover, command, dt=dt, window=window,
            )
            arms = (arm,)
            results_by_drum = (results,)
        else:
            first, second = (DRUM_TARGETS[drum].hover for drum in drums)
            results = {
                arm: approach_cost(kinematics, {arm: first, other: second}, command, dt, window)
                for arm, other in (('left', 'right'), ('right', 'left'))
            }
            best = min(results, key=lambda arm: results[arm][0])
            other = 'right' if best == 'left' else 'left'
            arms = (best, other) if isfinite(results[best][0]) else (None, None)
            results_by_drum = (results, {'left': results['right'], 'right': results['left']})

        for drum, arm, results in zip(drums, arms, results_by_drum):
            log.append({'time': beat_time, 'drum': drum, 'arm': arm,
                        'window': window, 'results': results, 'paired': len(drums) == 2})
        if arms[0] is None:
            continue
        assigned.extend((beat_time, drum, arm) for drum, arm in zip(drums, arms))
        command = results_by_drum[0][arms[0]][3]
        previous_recovery_end = beat_time + recovery_s
    return tuple(assigned), log
