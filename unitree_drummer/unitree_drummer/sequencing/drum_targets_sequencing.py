"""Drum contact and hover targets in the pelvis frame."""
from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class DrumTarget:
    contact: tuple[float, float, float]
    hover: tuple[float, float, float]

# Positions in pelvis coordinates (meters) for the default kit_z of -0.65 m.
# Hover is 5 cm along each head frame's +Z axis from contact.
DRUM_TARGETS = {
    'hi_hat_head': DrumTarget(
        contact=(0.46050, 0.74000, 0.23827),
        hover=(0.46539, 0.73950, 0.28803),
    ),
    'snare_head': DrumTarget(
        contact=(0.44550, 0.34500, 0.00000),
        hover=(0.44550, 0.34500, 0.05000),
    ),
    'ride_head': DrumTarget(
        contact=(0.77400, -0.67150, 0.36303),
        hover=(0.75446, -0.66113, 0.40787),
    ),
    'left_rack_tom_head': DrumTarget(
        contact=(0.85860, 0.14105, 0.21969),
        hover=(0.84533, 0.14985, 0.26709),
    ),
    'right_rack_tom_head': DrumTarget(
        contact=(0.85860, -0.19912, 0.22969),
        hover=(0.84533, -0.20792, 0.27709),
    ),
    'floor_tom_head': DrumTarget(
        contact=(0.62528, -0.59504, -0.06899),
        hover=(0.62528, -0.59504, -0.01899),
    ),
    'crash_head': DrumTarget(
        contact=(0.80800, 0.50850, 0.52389),
        hover=(0.78781, 0.49696, 0.56815),
    ),
}

DRUM_RADIUS = {
    'hi_hat_head': 0.18, 'snare_head': 0.18, 'ride_head': 0.25,
    'left_rack_tom_head': 0.15, 'right_rack_tom_head': 0.15,
    'floor_tom_head': 0.20, 'crash_head': 0.22,
}

def drum_disc(name):
    t = DRUM_TARGETS[name]
    c = np.asarray(t.contact)
    n = np.asarray(t.hover) - c
    return c, n / np.linalg.norm(n), DRUM_RADIUS[name]