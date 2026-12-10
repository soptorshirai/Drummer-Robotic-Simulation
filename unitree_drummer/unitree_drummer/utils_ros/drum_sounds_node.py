"""Play a drum sound whenever the drummer node reports a hit on /drum_hit.

The sounds are synthesized here (no audio files): decaying tones for the
drums, filtered noise and inharmonic partials for the cymbals. They are
written once to WAV files in a temporary folder and played with the first
command-line player found (paplay, aplay, afplay, or ffplay).
"""
import shutil
import subprocess
import tempfile
import wave
from pathlib import Path

import numpy as np

SAMPLE_RATE = 44100


def _envelope(t, decay_s):
    return np.exp(-t / decay_s)


def _sweep(t, f_start, f_end, sweep_s):
    """Sine whose pitch falls from f_start to f_end (a struck drum head)."""
    f = f_end + (f_start - f_end) * np.exp(-t / sweep_s)
    return np.sin(2 * np.pi * np.cumsum(f) / SAMPLE_RATE)


def _highpass_noise(n, rng, passes=2):
    x = rng.standard_normal(n)
    for _ in range(passes):          # each difference tilts the noise toward the top end
        x = np.diff(x, prepend=0.0)
    return x / np.max(np.abs(x))


def _metal(t, freqs, rng):
    """Inharmonic partials with random phases: the ring of a cymbal."""
    return sum(np.sin(2 * np.pi * f * t + rng.uniform(0, 2 * np.pi)) for f in freqs) / len(freqs)


def _tom(t, rng, f_start, f_end, decay_s):
    attack = rng.standard_normal(len(t)) * _envelope(t, 0.01)
    return _sweep(t, f_start, f_end, 0.08) * _envelope(t, decay_s) + 0.3 * attack


def synthesize(drum, seed=0):
    """Return one hit of `drum` as float samples in [-1, 1] at SAMPLE_RATE."""
    rng = np.random.default_rng(seed)
    length_s = {'crash_head': 2.0, 'ride_head': 1.6}.get(drum, 0.8)
    t = np.arange(int(length_s * SAMPLE_RATE)) / SAMPLE_RATE
    if drum == 'snare_head':
        body = (_sweep(t, 260, 180, 0.03) + 0.5 * np.sin(2 * np.pi * 330 * t)) * _envelope(t, 0.06)
        wires = _highpass_noise(len(t), rng, passes=1) * _envelope(t, 0.12)
        x = 0.6 * body + 0.8 * wires
    elif drum == 'hi_hat_head':
        x = _highpass_noise(len(t), rng) * _envelope(t, 0.05) \
            + 0.3 * _metal(t, (6020, 7410, 8330, 9670), rng) * _envelope(t, 0.04)
    elif drum == 'crash_head':
        x = 0.7 * _highpass_noise(len(t), rng) * _envelope(t, 0.7) \
            + 0.5 * _metal(t, (3170, 4230, 5390, 6110, 7480), rng) * _envelope(t, 0.5)
    elif drum == 'ride_head':
        ping = _metal(t, (2950, 4110, 5270, 6930), rng) * _envelope(t, 0.6)
        wash = _highpass_noise(len(t), rng) * _envelope(t, 0.3)
        x = 0.8 * ping + 0.25 * wash
    elif drum == 'left_rack_tom_head':
        x = _tom(t, rng, 240, 170, 0.25)
    elif drum == 'right_rack_tom_head':
        x = _tom(t, rng, 190, 135, 0.3)
    elif drum == 'floor_tom_head':
        x = _tom(t, rng, 140, 95, 0.4)
    else:
        raise ValueError(f'No sound for drum {drum!r}')
    x = x * np.minimum(1.0, t / 0.002)          # 2 ms fade-in avoids a click
    return 0.9 * x / np.max(np.abs(x))


def write_wav(path, samples):
    data = (np.clip(samples, -1, 1) * 32767).astype('<i2')
    with wave.open(str(path), 'wb') as f:
        f.setnchannels(1)
        f.setsampwidth(2)
        f.setframerate(SAMPLE_RATE)
        f.writeframes(data.tobytes())


def find_player():
    """Command that plays a WAV file, or None if no player is installed."""
    for command in (['paplay'], ['aplay', '-q'], ['afplay'],
                    ['ffplay', '-nodisp', '-autoexit', '-loglevel', 'quiet']):
        if shutil.which(command[0]):
            return command
    return None


def main(args=None):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from std_msgs.msg import String

    from ..sequencing.drum_targets_sequencing import DRUM_TARGETS

    class DrumSounds(Node):
        def __init__(self, folder):
            super().__init__('drum_sounds')
            self.player = find_player()
            if self.player is None:
                self.get_logger().warn('No audio player found (install pulseaudio-utils or '
                                       'alsa-utils): hits will be silent.')
            self.files = {}
            for drum in DRUM_TARGETS:
                self.files[drum] = Path(folder) / f'{drum}.wav'
                write_wav(self.files[drum], synthesize(drum))
            self.playing = []
            self.create_subscription(String, 'drum_hit', self.on_hit, 10)
            self.get_logger().info(f'Drum sounds ready ({len(self.files)} drums).')

        def on_hit(self, message):
            path = self.files.get(message.data)
            if path is None or self.player is None:
                return
            self.playing = [p for p in self.playing if p.poll() is None]   # reap finished
            self.playing.append(subprocess.Popen(
                [*self.player, str(path)],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            ))

    rclpy.init(args=args)
    with tempfile.TemporaryDirectory(prefix='drum_sounds_') as folder:
        node = DrumSounds(folder)
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
