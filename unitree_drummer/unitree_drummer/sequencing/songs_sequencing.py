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


# Whiplash solo (the "Caravan" ending solo from the film), simplified for two
# sticks. The film plays it at about 330 BPM, where a quarter note is 0.18 s,
# so the robot plays only beats 1 and 3 (0.36 s apart, just above the 0.35 s
# stroke limit) at the real tempo. It follows the solo's shape: swing time on
# the ride, a snare build, a run around the toms, two-stick unison hits, and a
# crash ending. Not a note-for-note transcription.
# Some notes are out of reach at this tempo (a hit 0.36 s after another leaves
# almost no time to move to a new drum). The planner skips those and the robot
# flashes red in RViz when each one comes up.
WHIPLASH_BPM = 330.0
_SWING = {1: ('ride_head',), 3: ('ride_head', 'hi_hat_head')}
_BUILD = {1: ('snare_head',), 3: ('snare_head', 'ride_head')}
_TOM_RUN_A = {1: ('snare_head',), 3: ('left_rack_tom_head',)}
_TOM_RUN_B = {1: ('right_rack_tom_head',), 3: ('floor_tom_head',)}
_UNISON = {1: ('snare_head', 'floor_tom_head'), 3: ('left_rack_tom_head', 'right_rack_tom_head')}
_CRASH_BAR = {1: ('crash_head', 'floor_tom_head'), 3: ('snare_head',)}
_LAST_HIT = {1: ('crash_head', 'floor_tom_head')}
WHIPLASH_BARS = ([_SWING] * 4 + [_BUILD] * 4 + [_TOM_RUN_A, _TOM_RUN_B] * 3
                 + [_UNISON] * 4 + [_CRASH_BAR] * 2 + [_LAST_HIT])


def whiplash_beat_line(start_s=3.0):
    return song_beat_line(WHIPLASH_BARS, WHIPLASH_BPM, start_s)


# "Ba dum tss" joke sting, one 4/4 bar counted "1-and-2":
#   beat 1 "ba" (eighth): snare, the and of 1 "dum" (eighth): snare,
#   beat 2 "tss" (quarter): crash, beats 3 and 4: rest.
# The bar is written on an eighth-note grid (8 per bar). Every gap is one eighth,
# and the crash needs about 0.5 s to get from the snare to the cymbal, so
# 60 BPM (0.5 s eighths) is the fastest tempo where all three hits land.
BA_DUM_TSS_BPM = 60.0
BA_DUM_TSS_BAR = {1: ('snare_head',), 2: ('snare_head',), 3: ('crash_head',)}
# The same rhythm as (drum, seconds after the first hit), for the keyboard's b key.
BA_DUM_TSS_PATTERN = (('snare_head', 0.0), ('snare_head', 0.5), ('crash_head', 1.0))


def ba_dum_tss_beat_line(start_s=3.0):
    return song_beat_line([BA_DUM_TSS_BAR], 2 * BA_DUM_TSS_BPM, start_s, beats_per_bar=8)


# Sweater Weather (The Neighbourhood), simplified for two sticks at about 124 BPM
# (0.48 s per quarter, so quarter notes fit; the eighth-note hi-hat is thinned
# to quarters and the bass drum is left out, as in Runaway Baby).
# Verse: hi-hat on every quarter (left arm) and snare on 2 and 4 (right arm).
# Chorus: the bigger sound moves to the ride (right arm) with the snare on 2
# and 4 (left arm). Both arms change drums between sections, so the bar before
# each change rests on beats 3 and 4 to give them time. It ends on crash + snare.
SWEATER_WEATHER_BPM = 124.0
_SW_VERSE = {1: ('hi_hat_head',), 2: ('hi_hat_head', 'snare_head'),
             3: ('hi_hat_head',), 4: ('hi_hat_head', 'snare_head')}
# Each verse opens with hi-hat + snare together so the right arm is on the snare
# from the first beat (otherwise it never gets time to move there).
_SW_VERSE_START = {1: ('hi_hat_head', 'snare_head'), 2: ('hi_hat_head', 'snare_head'),
                   3: ('hi_hat_head',), 4: ('hi_hat_head', 'snare_head')}
_SW_VERSE_END = {1: ('hi_hat_head',), 2: ('hi_hat_head', 'snare_head')}
_SW_CHORUS = {1: ('ride_head',), 2: ('ride_head', 'snare_head'),
              3: ('ride_head',), 4: ('ride_head', 'snare_head')}
_SW_CHORUS_END = {1: ('ride_head',), 2: ('ride_head', 'snare_head')}
_SW_FINAL = {1: ('crash_head', 'snare_head')}
SWEATER_WEATHER_BARS = ([_SW_VERSE_START] + [_SW_VERSE] * 2 + [_SW_VERSE_END] + [_SW_CHORUS] * 3 + [_SW_CHORUS_END]
                        + [_SW_VERSE_START] + [_SW_VERSE] * 2 + [_SW_VERSE_END] + [_SW_CHORUS] * 3 + [_SW_CHORUS_END]
                        + [_SW_FINAL])


def sweater_weather_beat_line(start_s=3.0):
    return song_beat_line(SWEATER_WEATHER_BARS, SWEATER_WEATHER_BPM, start_s)
