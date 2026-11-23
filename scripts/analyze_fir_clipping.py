"""Analyze clipping in the toy-dac ASRC and halfband cascade."""

from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import soundfile as sf
from scipy.signal import lfilter


COEFF_FILE = (Path(__file__).resolve().parent.parent / "fpga" / "toy-dac" /
              "src" / "rtl" / "frac_asrc.mem")
SCALE = 1 << 31
MIN_SAMPLE = -SCALE
MAX_SAMPLE = SCALE - 1
PHASES = 256
TAPS = 64
ASRC_FACTOR = 8
HALFBAND = np.array(
    [-960, 0, 4258, 0, -18003, 0, 80241, 0,
     80241, 0, -18003, 0, 4258, 0, -960],
    dtype=np.float64,
) / (1 << 17)
# 63 ASRC history samples plus the three halfband impulse responses.
TAIL_FRAMES = 68


def load_coefficients(path: Path = COEFF_FILE) -> np.ndarray:
    """Load the hardware's signed Q1.17 coefficient table."""
    values = []
    for line in path.read_text(encoding="ascii").splitlines():
        line = line.split("//", 1)[0].strip()
        if line:
            value = int(line, 16)
            if not 0 <= value < (1 << 18):
                raise ValueError(f"invalid 18-bit coefficient in {path}: {line}")
            values.append(value - (1 << 18) if value & (1 << 17) else value)
    if len(values) != (PHASES + 1) * TAPS:
        raise ValueError(f"expected {(PHASES + 1) * TAPS} coefficients in {path}, got {len(values)}")
    return np.asarray(values, dtype=np.float64).reshape(PHASES + 1, TAPS) / (1 << 17)


@dataclass
class ClipStats:
    total: int = 0
    clipped: int = 0
    longest: int = 0
    trailing: int = 0

    def update(self, mask: np.ndarray) -> None:
        """Count consecutive clips, carrying streaks across block boundaries."""
        n = len(mask)
        if n == 0:
            return
        self.total += n
        self.clipped += int(np.count_nonzero(mask))
        ends = np.flatnonzero(np.diff(np.r_[False, mask, False].astype(np.int8)))
        if len(ends) == 0:
            self.trailing = 0
            return
        starts, stops = ends[::2], ends[1::2]
        lengths = stops - starts
        if starts[0] == 0:
            lengths[0] += self.trailing
        self.longest = max(self.longest, int(np.max(lengths)))
        self.trailing = int(lengths[-1]) if stops[-1] == n else 0

    @property
    def percent(self) -> float:
        return 100.0 * self.clipped / self.total if self.total else 0.0


def quantize_and_clamp(samples: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Approximate the RTL's round-half-up and signed 32-bit saturation."""
    rounded = np.floor(samples * SCALE + 0.5)
    clipped = (rounded < MIN_SAMPLE) | (rounded > MAX_SAMPLE)
    return np.clip(rounded, MIN_SAMPLE, MAX_SAMPLE) / SCALE, clipped


class FractionalASRC:
    def __init__(self, coefficients: np.ndarray, channels: int, phase: int):
        self.coefficients = coefficients[phase:PHASES:32]
        self.state = np.zeros((ASRC_FACTOR, TAPS - 1, channels))

    def process(self, samples: np.ndarray) -> np.ndarray:
        result = np.empty((len(samples), ASRC_FACTOR, samples.shape[1]))
        for phase in range(ASRC_FACTOR):
            result[:, phase, :], self.state[phase] = lfilter(
                self.coefficients[phase], [1.0], samples, axis=0, zi=self.state[phase]
            )
        return result.reshape(-1, samples.shape[1])


class Halfband:
    def __init__(self, channels: int):
        self.state = np.zeros((len(HALFBAND) - 1, channels))
        self.history = np.zeros((7, channels))

    def process(self, samples: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        even, self.state = lfilter(HALFBAND, [1.0], samples, axis=0, zi=self.state)
        even, clipped = quantize_and_clamp(even)
        delayed = np.concatenate((self.history, samples), axis=0)
        odd = delayed[:len(samples)]
        self.history = delayed[-7:].copy()
        out = np.empty((len(samples) * 2, samples.shape[1]))
        flags = np.zeros(out.shape, dtype=bool)
        out[0::2], out[1::2] = even, odd
        flags[0::2] = clipped
        return out, flags


class FIRAnalyzer:
    def __init__(self, channels: int, coefficients: np.ndarray, phase: int = 0):
        if channels < 1:
            raise ValueError("at least one channel is required")
        if not 0 <= phase < 32:
            raise ValueError("phase must be between 0 and 31")
        self.fractional = FractionalASRC(coefficients, channels, phase)
        self.halfbands = [Halfband(channels) for _ in range(3)]
        self.stats = [[ClipStats() for _ in range(channels)] for _ in range(4)]

    def process(self, samples: np.ndarray) -> None:
        fractional, flags = quantize_and_clamp(self.fractional.process(samples))
        self._record(0, flags)
        for index, halfband in enumerate(self.halfbands, 1):
            fractional, flags = halfband.process(fractional)
            self._record(index, flags)

    def _record(self, stage: int, flags: np.ndarray) -> None:
        for channel, stats in enumerate(self.stats[stage]):
            stats.update(flags[:, channel])


def analyze_file(path: Path, attenuation_db: float, phase: int,
                 block_frames: int) -> tuple[FIRAnalyzer, int]:
    if not math.isfinite(attenuation_db) or attenuation_db < 0:
        raise ValueError("attenuation must be a finite, non-negative number of dB")
    if block_frames < 1:
        raise ValueError("block size must be positive")
    gain = 10.0 ** (-attenuation_db / 20.0)
    coefficients = load_coefficients()
    with sf.SoundFile(path) as audio:
        if audio.samplerate not in (44100, 48000):
            raise ValueError(f"unsupported sample rate {audio.samplerate} Hz; use 44100 or 48000 Hz")
        if audio.channels not in (1, 2):
            raise ValueError(f"expected mono or stereo audio, got {audio.channels} channels")
        if audio.frames == 0:
            raise ValueError("audio file is empty")
        print(f"File: {path}")
        print(f"Input: {audio.frames:,} frames, {audio.channels} channel(s), "
              f"{audio.samplerate:,} Hz, {audio.subtype}")
        print(f"Attenuation: {attenuation_db:g} dB; ASRC phase offset: {phase}/256")
        analyzer = FIRAnalyzer(audio.channels, coefficients, phase)
        frames_read = 0
        while True:
            samples = audio.read(block_frames, dtype="float64", always_2d=True)
            if len(samples) == 0:
                break
            frames_read += len(samples)
            if not np.all(np.isfinite(samples)) or np.any(samples < -1.0) or np.any(samples > 1.0):
                raise ValueError("audio contains non-finite or out-of-range samples; expected [-1, 1]")
            # +1.0 in floating-point files maps to the largest legal 32-bit input.
            samples = np.minimum(samples, MAX_SAMPLE / SCALE) * gain
            analyzer.process(samples)
        if frames_read != audio.frames:
            raise ValueError(f"audio ended early: read {frames_read} of {audio.frames} frames")
        analyzer.process(np.zeros((TAIL_FRAMES, audio.channels)))
        return analyzer, audio.samplerate


def print_report(analyzer: FIRAnalyzer, sample_rate: int) -> None:
    print(f"\nFilter output statistics, per channel (includes {TAIL_FRAMES} zero input frames for tail):")
    print("Clipping means the rounded pre-clamp value exceeds the signed 32-bit rails.")
    print("Counts are separate per stage; they must not be added as unique events.")
    print(f"{'Stage':<12} {'Channel':<8} {'Rate (Hz)':>12} {'Samples':>14} "
          f"{'Clipped':>12} {'Clipped %':>11} {'Longest streak':>15}")
    for stage, name in enumerate(("ASRC", "Halfband 1", "Halfband 2", "Halfband 3")):
        rate = sample_rate * ASRC_FACTOR * (1 << stage)
        for channel, stats in enumerate(analyzer.stats[stage]):
            label = ("L", "R")[channel] if len(analyzer.stats[stage]) == 2 else "Mono"
            print(f"{name:<12} {label:<8} {rate:>12,} {stats.total:>14,} "
                  f"{stats.clipped:>12,} {stats.percent:>10.6f}% {stats.longest:>15,}")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("audio_file", type=Path, help="audio file readable by libsndfile (e.g. WAV or FLAC)")
    parser.add_argument("--attenuation-db", type=float, default=0.0,
                        help="input attenuation in dB, before the ASRC (default: 0)")
    parser.add_argument("--phase", type=int, default=0, choices=range(32), metavar="0..31",
                        help="fixed ASRC phase offset in 1/256-input-sample units (default: 0)")
    parser.add_argument("--block-frames", type=int, default=4096,
                        help="input frames per processing block (default: 4096)")
    args = parser.parse_args(argv)
    try:
        analyzer, sample_rate = analyze_file(
            args.audio_file, args.attenuation_db, args.phase, args.block_frames
        )
        print_report(analyzer, sample_rate)
    except (OSError, ValueError, sf.LibsndfileError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
