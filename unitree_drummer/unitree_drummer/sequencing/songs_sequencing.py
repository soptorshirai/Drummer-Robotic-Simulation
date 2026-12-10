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


# Simple Man (Lynyrd Skynyrd), simplified for two sticks. A slow ballad, about
# 60 BPM with a 12/8 feel; its triplet hi-hat (0.33 s apart) is too fast for the
# 0.35 s stroke limit, so the groove keeps the quarter-note pulse. The slow tempo
# leaves time for crashes and tom fills. Bars are written on an eighth-note grid
# (8 slots per bar, slot 1 = beat 1, slot 3 = beat 2, ...). No bass drum.
# Each fill ends on beat 4, leaving a full beat to move to the next section's first drums.
SIMPLE_MAN_BPM = 60.0
_SM_VERSE = {1: ('hi_hat_head', 'snare_head'), 3: ('hi_hat_head', 'snare_head'),
             5: ('hi_hat_head',), 7: ('hi_hat_head', 'snare_head')}
_SM_VERSE_FILL = {1: ('hi_hat_head',), 3: ('hi_hat_head', 'snare_head'),
                  5: ('left_rack_tom_head',), 7: ('floor_tom_head',)}
_SM_CHORUS = {1: ('crash_head', 'snare_head'), 3: ('ride_head', 'snare_head'),
              5: ('ride_head',), 7: ('ride_head', 'snare_head')}
_SM_CHORUS_FILL = {1: ('ride_head',), 3: ('ride_head', 'snare_head'),
                   5: ('snare_head',), 6: ('snare_head',), 7: ('floor_tom_head',)}
_SM_END = {1: ('crash_head', 'snare_head')}  # crash + floor tom together is out of reach
SIMPLE_MAN_BARS = ([_SM_VERSE] * 3 + [_SM_VERSE_FILL] + [_SM_CHORUS] * 3 + [_SM_CHORUS_FILL]
                   + [_SM_VERSE] * 3 + [_SM_VERSE_FILL] + [_SM_CHORUS] * 3 + [_SM_CHORUS_FILL]
                   + [_SM_END])


def simple_man_beat_line(start_s=3.0):
    return song_beat_line(SIMPLE_MAN_BARS, 2 * SIMPLE_MAN_BPM, start_s, beats_per_bar=8)


# Nothing Else Matters (Metallica), simplified for two sticks. The drums play in
# 6/8 at about 142 eighth notes per minute (0.42 s apart), so every eighth fits
# the 0.35 s stroke limit. Bars use 6 eighth-note slots; the backbeat is on slot 4.
# Verse: hi-hat on every eighth (left arm), snare on 4 (right arm).
# Chorus: crash on every eighth (left arm), snare on 1 and 4 (right arm). The
# arms cannot swap sides between eighths, so the chorus has no ride. (With the
# crash only on 1 and 4 the stick waited longer over the cymbal and missed it.) A snare + floor
# tom hit, then a rest, leads into each chorus. Ends on crash + snare. No bass drum.
NOTHING_ELSE_MATTERS_EIGHTHS_PER_MIN = 142.0
_NEM_VERSE_START = {1: ('hi_hat_head', 'snare_head'), 2: ('hi_hat_head',), 3: ('hi_hat_head',),
                    4: ('hi_hat_head', 'snare_head'), 5: ('hi_hat_head',), 6: ('hi_hat_head',)}
_NEM_VERSE = {1: ('hi_hat_head',), 2: ('hi_hat_head',), 3: ('hi_hat_head',),
              4: ('hi_hat_head', 'snare_head'), 5: ('hi_hat_head',), 6: ('hi_hat_head',)}
_NEM_FILL = {1: ('hi_hat_head',), 2: ('hi_hat_head',), 4: ('snare_head', 'floor_tom_head')}
_NEM_CHORUS = {1: ('crash_head', 'snare_head'), 2: ('crash_head',), 3: ('crash_head',),
               4: ('crash_head', 'snare_head'), 5: ('crash_head',), 6: ('crash_head',)}
# Last chorus bar before a verse rests on 5 and 6 so the left arm can get back to the hi-hat.
_NEM_CHORUS_END = {slot: drums for slot, drums in _NEM_CHORUS.items() if slot <= 4}
_NEM_END = {1: ('crash_head', 'snare_head')}
NOTHING_ELSE_MATTERS_BARS = ([_NEM_VERSE_START] + [_NEM_VERSE] * 6 + [_NEM_FILL]
                             + [_NEM_CHORUS] * 3 + [_NEM_CHORUS_END]
                             + [_NEM_VERSE_START] + [_NEM_VERSE] * 6 + [_NEM_FILL] + [_NEM_CHORUS] * 4
                             + [_NEM_END])


def nothing_else_matters_beat_line(start_s=3.0):
    return song_beat_line(NOTHING_ELSE_MATTERS_BARS, NOTHING_ELSE_MATTERS_EIGHTHS_PER_MIN,
                          start_s, beats_per_bar=6)


# Back in Black (AC/DC), simplified for two sticks at about 94 BPM (0.64 s per
# quarter; the eighth-note hi-hat is thinned to quarters, no bass drum).
# Intro: the hi-hat count-in. Verse: hi-hat on every beat (left arm), snare on
# 2 and 4 (right arm). Chorus: crash on every beat (left arm), snare on 2 and 4.
# The left arm moves between hi-hat and crash, so the bar before each change
# rests on beat 4. Ends on crash + snare.
BACK_IN_BLACK_BPM = 94.0
_BIB_COUNT_IN = {1: ('hi_hat_head',), 2: ('hi_hat_head',), 3: ('hi_hat_head',), 4: ('hi_hat_head',)}
_BIB_VERSE_START = {1: ('hi_hat_head', 'snare_head'), 2: ('hi_hat_head', 'snare_head'),
                    3: ('hi_hat_head',), 4: ('hi_hat_head', 'snare_head')}
_BIB_VERSE = {1: ('hi_hat_head',), 2: ('hi_hat_head', 'snare_head'),
              3: ('hi_hat_head',), 4: ('hi_hat_head', 'snare_head')}
_BIB_VERSE_END = {1: ('hi_hat_head',), 2: ('hi_hat_head', 'snare_head'), 3: ('hi_hat_head',)}
_BIB_CHORUS = {1: ('crash_head',), 2: ('crash_head', 'snare_head'),
               3: ('crash_head',), 4: ('crash_head', 'snare_head')}
_BIB_CHORUS_END = {1: ('crash_head',), 2: ('crash_head', 'snare_head'), 3: ('crash_head',)}
_BIB_END = {1: ('crash_head', 'snare_head')}
BACK_IN_BLACK_BARS = ([_BIB_COUNT_IN] * 2
                      + [_BIB_VERSE_START] + [_BIB_VERSE] * 2 + [_BIB_VERSE_END]
                      + [_BIB_CHORUS] * 3 + [_BIB_CHORUS_END]
                      + [_BIB_VERSE_START] + [_BIB_VERSE] * 2 + [_BIB_VERSE_END]
                      + [_BIB_CHORUS] * 3 + [_BIB_CHORUS_END] + [_BIB_END])


def back_in_black_beat_line(start_s=3.0):
    return song_beat_line(BACK_IN_BLACK_BARS, BACK_IN_BLACK_BPM, start_s)


# Back in Black with every hi-hat eighth note (still no bass drum), slowed down
# until all of it fits: at 85 BPM (instead of about 94) every note lands. Bars use 8 eighth-note slots: hi-hat on every eighth,
# snare on 2 and 4 (slots 3 and 7). The chorus moves the eighths to the crash.
BACK_IN_BLACK_FULL_BPM = 85.0  # eighths 0.353 s apart: the fastest tempo the 0.35 s stroke allows
_BIBF_COUNT_IN = {slot: ('hi_hat_head',) for slot in range(1, 9)}
# The first count-in hit adds the snare so the right arm is on it before the verse
# (at eighth-note speed it never has time to get there later).
_BIBF_FIRST_COUNT_IN = {**_BIBF_COUNT_IN, 1: ('hi_hat_head', 'snare_head')}
_BIBF_VERSE_START = {**_BIBF_COUNT_IN, 1: ('hi_hat_head', 'snare_head'),
                     3: ('hi_hat_head', 'snare_head'), 7: ('hi_hat_head', 'snare_head')}
_BIBF_VERSE = {**_BIBF_COUNT_IN, 3: ('hi_hat_head', 'snare_head'), 7: ('hi_hat_head', 'snare_head')}
_BIBF_VERSE_END = {slot: drums for slot, drums in _BIBF_VERSE.items() if slot <= 5}
_BIBF_CHORUS = {slot: tuple('crash_head' if d == 'hi_hat_head' else d for d in drums)
                for slot, drums in _BIBF_VERSE.items()}
_BIBF_CHORUS_START = {**_BIBF_CHORUS, 1: ('crash_head', 'snare_head')}
_BIBF_CHORUS_END = {slot: drums for slot, drums in _BIBF_CHORUS.items() if slot <= 5}
_BIBF_END = {1: ('crash_head', 'snare_head')}
BACK_IN_BLACK_FULL_BARS = ([_BIBF_FIRST_COUNT_IN, _BIBF_COUNT_IN]
                           + [_BIBF_VERSE_START] + [_BIBF_VERSE] * 2 + [_BIBF_VERSE_END]
                           + [_BIBF_CHORUS_START] + [_BIBF_CHORUS] * 2 + [_BIBF_CHORUS_END]
                           + [_BIBF_VERSE_START] + [_BIBF_VERSE] * 2 + [_BIBF_VERSE_END]
                           + [_BIBF_CHORUS_START] + [_BIBF_CHORUS] * 2 + [_BIBF_CHORUS_END]
                           + [_BIBF_END])


def back_in_black_full_beat_line(start_s=3.0, bpm=BACK_IN_BLACK_FULL_BPM):
    return song_beat_line(BACK_IN_BLACK_FULL_BARS, 2 * bpm, start_s, beats_per_bar=8)
