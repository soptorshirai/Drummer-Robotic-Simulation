"""Assign an arm to every beat, in time order, using the simulated arm cost."""
from .choose_arm_sequencing import choose_arm_sequencing
from .drum_targets_sequencing import DRUM_TARGETS


def assign_arms_sequencing(kinematics, beats, start_command, downstroke_s, recovery_s, dt=0.01):
    """Greedily give each (time, drum) beat to the cheaper arm that reaches its hover in time.

    The robot state is carried forward: each beat is scored from where the previous
    played beat left the arms. The controller moves one arm at a time, so an arm's
    approach window opens when the previous played beat's recovery ends.

    Returns (assigned, log):
      assigned: ((time, drum, arm), ...) for the beats that will be played
      log:      one dict per input beat with the chosen arm (None = skipped),
                the free time (window), and each arm's (cost, terms, info, command)
    """
    command = dict(start_command)
    previous_recovery_end = 0.0
    assigned, log = [], []
    for beat_time, drum in beats:
        window = (beat_time - downstroke_s) - previous_recovery_end
        hover = DRUM_TARGETS[drum].hover
        arm, results = choose_arm_sequencing(kinematics, hover, command, dt=dt, window=window)
        log.append({'time': beat_time, 'drum': drum, 'arm': arm,
                    'window': window, 'results': results})
        if arm is None:
            continue
        assigned.append((beat_time, drum, arm))
        command = results[arm][3]
        previous_recovery_end = beat_time + recovery_s
    return tuple(assigned), log
