"""
Loud alarm for the end of a long approach.

Two patterns, written once as WAV files at full amplitude into the temp folder and played in a loop with winsound
(Windows). On other systems, or if the sound cannot be played, the Tk bell is used. The control window shows a
popup with a "Silence" button; the alarm also stops by itself after max_s seconds.
"""

import math
import struct
import tempfile
import threading
import wave
from pathlib import Path

try:
    import winsound
except ImportError:                      # not Windows: tests and other systems
    winsound = None

RATE = 22050

# (frequency Hz or 0 for silence, seconds)
PATTERNS = {
    "tunneling": [(880, 0.18), (0, 0.05), (1175, 0.18), (0, 0.05), (1568, 0.35), (0, 0.6)],   # rising: good news
    "failed": [(440, 0.5), (0, 0.15), (330, 0.7), (0, 0.8)],                                 # falling: look at it
}


def _wav_bytes(pattern, volume=1.0):
    frames = bytearray()
    for f, dur in pattern:
        n = int(RATE * dur)
        for k in range(n):
            if f <= 0:
                v = 0.0
            else:
                env = min(1.0, k / (0.005 * RATE), (n - k) / (0.005 * RATE))      # 5 ms ramps: no clicks
                # square-ish wave: louder than a sine at the same peak level
                s = math.sin(2 * math.pi * f * k / RATE)
                v = env * max(-1.0, min(1.0, 3.0 * s))
            frames += struct.pack("<h", int(32000 * volume * v))
    return bytes(frames)


def wav_file(name):
    """Path of the WAV file of a pattern (written on first use)."""
    path = Path(tempfile.gettempdir()) / f"stm_alarm_{name}.wav"
    if not path.exists():
        with wave.open(str(path), "wb") as w:
            w.setnchannels(1)
            w.setsampwidth(2)
            w.setframerate(RATE)
            w.writeframes(_wav_bytes(PATTERNS[name]))
    return path


class Alarm:
    """start(name) plays a pattern in a loop until stop() (or max_s seconds). bell: fallback callable (Tk bell)."""

    def __init__(self, bell=None, max_s=300.0):
        self.bell = bell
        self.max_s = max_s
        self.active = None
        self._timer = None
        self._bell_thread = None

    def start(self, name):
        self.stop()
        self.active = name
        played = False
        if winsound is not None:
            try:
                winsound.PlaySound(str(wav_file(name)), winsound.SND_FILENAME | winsound.SND_ASYNC | winsound.SND_LOOP)
                played = True
            except Exception:
                played = False
        if not played and self.bell is not None:
            self._bell_thread = threading.Thread(target=self._bell_loop, daemon=True)
            self._bell_thread.start()
        self._timer = threading.Timer(self.max_s, self.stop)
        self._timer.daemon = True
        self._timer.start()
        return played

    def _bell_loop(self):
        import time
        while self.active:
            try:
                self.bell()
            except Exception:
                return
            time.sleep(0.7)

    def stop(self):
        self.active = None
        if self._timer is not None:
            self._timer.cancel()
            self._timer = None
        if winsound is not None:
            try:
                winsound.PlaySound(None, 0)
            except Exception:
                pass


def should_alarm(steps, min_steps=10):
    """Only an approach that took more than min_steps coarse steps sounds the alarm (manual retract-and-approach
    tests with a few steps stay quiet)."""
    return steps > min_steps
