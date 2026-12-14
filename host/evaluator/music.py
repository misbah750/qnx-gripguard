"""Original background music for the demo video, synthesized from sine waves (no samples, no third-party rights).

A calm A-minor progression (Am9, Fmaj7, Cadd9, G6) at 92 BPM:
- soft detuned pads;
- a sine bass;
- a plucked arpeggio with a ping-pong echo, from `pulse_from` seconds;
- a soft low pulse on beats 1 and 3 between `pulse_from` and `pulse_to`;
- a quiet rising swell into each scene change.
The result sits at about -18 dBFS RMS (peaks under -1 dBFS), leaving room for a voice-over.

    from evaluator.music import make_music
    make_music(140.0, "music.wav", swells=[12.0, 25.5], pulse_from=30.0, pulse_to=130.0)
"""
from __future__ import annotations

import math
import wave
from typing import Sequence

import numpy as np

SR = 48000
BPM = 92.0
BEAT = 60.0 / BPM
CHORD_LEN = 8 * BEAT  # two bars

# MIDI notes: pad voicing, bass root, arpeggio tones
PROGRESSION = [
    ([57, 60, 64, 67, 71], 45, [69, 72, 76, 79, 83, 79, 76, 72]),   # Am9
    ([53, 57, 60, 64, 67], 41, [65, 69, 72, 76, 79, 76, 72, 69]),   # Fmaj7(9)
    ([55, 60, 62, 64, 67], 36, [67, 72, 74, 76, 79, 76, 74, 72]),   # Cadd9/G
    ([55, 59, 62, 64, 69], 43, [67, 71, 74, 76, 81, 76, 74, 71]),   # G6(9)
]


def hz(m: float) -> float:
    return 440.0 * 2 ** ((m - 69) / 12)


def _env(n: int, attack: float, release: float) -> np.ndarray:
    t = np.arange(n) / SR
    a = np.clip(t / attack, 0, 1)
    r = np.clip((n / SR - t) / release, 0, 1)
    return (np.sin(a * math.pi / 2) ** 2) * (np.sin(r * math.pi / 2) ** 2)


def _soft_saw(f: float, n: int, phase: float = 0.0, harmonics: int = 6) -> np.ndarray:
    t = np.arange(n) / SR
    out = np.zeros(n)
    for k in range(1, harmonics + 1):
        if f * k > 9000:
            break
        out += np.sin(2 * math.pi * f * k * t + phase * k) * (0.72 ** (k - 1)) / k
    return out


def make_music(duration: float, path: str, swells: Sequence[float] = (), pulse_from: float = 1e9,
               pulse_to: float = 1e9, seed: int = 7) -> None:
    rng = np.random.default_rng(seed)
    n = int(duration * SR) + SR
    L = np.zeros(n)
    R = np.zeros(n)

    # pads and bass, one chord every two bars, overlapping by the release
    k = 0
    t0 = 0.0
    while t0 < duration + 0.5:
        notes, root, _ = PROGRESSION[k % len(PROGRESSION)]
        start = int(t0 * SR)
        length = int((CHORD_LEN + 2.4) * SR)
        end = min(n, start + length)
        m = end - start
        env = _env(m, 1.8, 2.4)
        for j, note in enumerate(notes):
            f = hz(note)
            for det, pan in ((-6.0, 0.25), (6.0, 0.75)):
                v = _soft_saw(f * 2 ** (det / 1200), m, phase=rng.uniform(0, 2 * math.pi), harmonics=5)
                g = 0.055 * env
                L[start:end] += v * g * (1 - pan)
                R[start:end] += v * g * pan
        tb = np.arange(m) / SR
        bass = (np.sin(2 * math.pi * hz(root) * tb) + 0.18 * np.sin(4 * math.pi * hz(root) * tb)) * 0.16 * env
        L[start:end] += bass
        R[start:end] += bass
        k += 1
        t0 += CHORD_LEN

    # plucked arpeggio, eighth notes, with a ping-pong echo
    arp_l = np.zeros(n)
    arp_r = np.zeros(n)
    step = BEAT / 2
    tt = max(0.0, pulse_from - 4 * BEAT)
    while tt < min(duration - 2.0, pulse_to + 4 * BEAT):
        chord = int(tt // CHORD_LEN) % len(PROGRESSION)
        idx = int(round((tt % CHORD_LEN) / step)) % 8
        f = hz(PROGRESSION[chord][2][idx])
        s = int(tt * SR)
        m = min(int(0.9 * SR), n - s)
        tb = np.arange(m) / SR
        v = (np.sin(2 * math.pi * f * tb) + 0.25 * np.sin(4 * math.pi * f * tb)) * np.exp(-tb / 0.22)
        v *= np.clip(tb / 0.004, 0, 1)
        ramp = np.clip((tt - pulse_from + 4 * BEAT) / (8 * BEAT), 0, 1) * np.clip((pulse_to + 4 * BEAT - tt) / (8 * BEAT), 0, 1)
        g = 0.05 * ramp * (1.0 if idx % 2 == 0 else 0.8)
        arp_l[s:s + m] += v * g
        arp_r[s:s + m] += v * g
        tt += step
    d = int(0.75 * BEAT * SR)
    echo_l = np.zeros(n)
    echo_r = np.zeros(n)
    echo_r[d:] += arp_l[:n - d] * 0.42
    echo_l[2 * d:] += arp_l[:n - 2 * d] * 0.24
    echo_r[3 * d:] += arp_l[:n - 3 * d] * 0.13
    L += arp_l + echo_l
    R += arp_r + echo_r

    # soft low pulse on beats 1 and 3
    tt = pulse_from
    while tt < min(pulse_to, duration - 1.0):
        s = int(tt * SR)
        m = min(int(0.35 * SR), n - s)
        tb = np.arange(m) / SR
        f = 48 + 40 * np.exp(-tb / 0.03)
        ph = 2 * math.pi * np.cumsum(f) / SR
        v = np.sin(ph) * np.exp(-tb / 0.12) * np.clip(tb / 0.003, 0, 1)
        fade = min(1.0, (tt - pulse_from) / (4 * BEAT), max(0.0, (pulse_to - tt) / (4 * BEAT)))
        L[s:s + m] += v * 0.20 * fade
        R[s:s + m] += v * 0.20 * fade
        tt += 2 * BEAT

    # a quiet rising swell into each scene change
    for sw in swells:
        s0 = int((sw - 1.0) * SR)
        if s0 < 0:
            continue
        m = min(int(1.15 * SR), n - s0)
        noise = rng.normal(0, 1, m)
        noise = np.convolve(noise, np.ones(24) / 24, mode="same")  # take the hiss off
        tb = np.arange(m) / SR
        env = (tb / 1.0) ** 2.2 * np.clip((1.15 - tb) / 0.15, 0, 1)
        L[s0:s0 + m] += noise * env * 0.07
        R[s0:s0 + m] += noise[::-1] * env * 0.07

    # master: gentle saturation, fades, normalise to -1 dBFS peak
    out = np.stack([L, R], axis=1)[: int(duration * SR)]
    out = np.tanh(out * 1.2) / 1.2
    t = np.arange(len(out)) / SR
    fade = np.clip(t / 1.5, 0, 1) * np.clip((duration - t) / 3.0, 0, 1)
    out *= fade[:, None]
    rms = np.sqrt(np.mean(out ** 2)) + 1e-9
    out *= 10 ** (-18 / 20) / rms  # calm bed: about -18 dBFS RMS, room for a voice-over
    peak = np.max(np.abs(out)) + 1e-9
    if peak > 10 ** (-1 / 20):
        out *= 10 ** (-1 / 20) / peak
    pcm = (np.clip(out, -1, 1) * 32767).astype(np.int16)
    with wave.open(path, "wb") as w:
        w.setnchannels(2)
        w.setsampwidth(2)
        w.setframerate(SR)
        w.writeframes(pcm.tobytes())


def levels(path: str):
    """Peak and RMS in dBFS of a 16-bit WAV."""
    with wave.open(path, "rb") as w:
        x = np.frombuffer(w.readframes(w.getnframes()), np.int16).astype(np.float64) / 32768
    peak = 20 * math.log10(np.max(np.abs(x)) + 1e-12)
    rms = 20 * math.log10(np.sqrt(np.mean(x ** 2)) + 1e-12)
    return peak, rms
