"""Songs written as bars of beats, turned into a timed beat line for the trajectory node."""

# A bar maps a beat number (1-based, quarter notes) to the drums hit on it.
# The node allows at most two drums per beat, and every hit needs
# DOWNSTROKE_S + RECOVERY_S = 0.35 s, so at 164 BPM (0.366 s per quarter)
# only quarter notes fit. Eighth-note parts are thinned to quarters.
# The arm planner (assign_arms_sequencing) still drops any note an arm cannot
# reach in time, so new songs should be checked by planning them once.


def song_beat_line(bars, bpm, start_s=3.0, beats_per_bar=4):
    """Return ((time_s, drum), ...) for the given bars at the given tempo.

    start_s leaves time for the arms to reach their first drums.
    """
    beat_s = 60.0 / bpm
    beat_line = []
    for bar_index, bar in enumerate(bars):
        for beat, drums in sorted(bar.items()):
            time_s = round(start_s + (bar_index * beats_per_bar + beat - 1) * beat_s, 6)
            beat_line.extend((time_s, drum) for drum in drums)
    return tuple(beat_line)


# Runaway Baby (Bruno Mars), simplified for two sticks at the original 164 BPM.
# The ride keeps time on every quarter (right arm; the hi-hat is too far left
# for it) and the snare plays the backbeat on 2 and 4 (left arm). The bass drum
# is left out: both sticks are busy on every beat. The song stops after beat 2
# of the last groove bar and ends on a snare + floor tom hit on the next downbeat.
# (A crash there is not reachable in time.)
RUNAWAY_BABY_BPM = 164.0
_GROOVE = {1: ('ride_head',), 2: ('ride_head', 'snare_head'),
           3: ('ride_head',), 4: ('ride_head', 'snare_head')}
_ENDING = {1: ('ride_head',), 2: ('ride_head', 'snare_head')}
_FINAL = {1: ('snare_head', 'floor_tom_head')}
RUNAWAY_BABY_BARS = [_GROOVE] * 8 + [_ENDING, _FINAL]


def runaway_baby_beat_line(start_s=3.0):
    return song_beat_line(RUNAWAY_BABY_BARS, RUNAWAY_BABY_BPM, start_s)
