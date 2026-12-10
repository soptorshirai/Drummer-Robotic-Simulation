"""Primary task reference: a timed approach from wherever the tip is to a drum's hover point."""
import numpy as np

from ..utils_ros.TrajectoryUtils import goto, goto5

APPROACH_MAX_S = 1.0  # seconds; long windows arrive after this and then hold at hover

# Rest-to-rest spline profiles, chosen with the node's `spline` parameter (spline:=cubic|quintic).
# Cubic: zero velocity at both ends. Quintic: zero velocity and acceleration at both ends
# (smoother joins between approach, downstroke and recovery, but about 25% higher peak speed).
SPLINES = {'cubic': goto, 'quintic': goto5}


def approach_duration(window):
    """How long the approach spline lasts, given the free time before the downstroke."""
    return max(0.0, min(window, APPROACH_MAX_S))


def approach_trajectory_primarytask(t, window, p_start, p_hover, profile='cubic'):
    """Return (p, v) at time t after the window opens.

    A cubic or quintic (profile) from p_start to p_hover that arrives on time, at rest.
    After it arrives (or if there is no time at all) it holds at p_hover.
    """
    p_start = np.asarray(p_start, dtype=float)
    p_hover = np.asarray(p_hover, dtype=float)
    T = approach_duration(window)
    if T <= 0.0 or t >= T:
        return p_hover, np.zeros(3)
    return SPLINES[profile](max(t, 0.0), T, p_start, p_hover)
