"""Compare FFTs of two asrc_spur_tb audio CSV captures.

Example:
    python scripts/plot_asrc_fft.py matched_audio.csv offset_audio.csv

The upper plot shows the audio band, and the lower plot zooms in around
the 1 kHz tone. Both frequency axes are logarithmic; DC is not plotted.
Levels are peak-amplitude dBFS, using a periodic Hann
window corrected for coherent gain. The captures may include servo
acquisition, so leakage or sidebands are not necessarily steady-state spurs.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def load_capture(path: Path) -> tuple[np.ndarray, float]:
    """Load signed PCM and infer the uniform output rate from timestamps."""
    with path.open(encoding="ascii") as source:
        columns = source.readline().strip().split(",")
        required = ("index", "output_time_ps", "data_out")
        if any(name not in columns for name in required):
            raise ValueError(f"{path}: expected CSV columns {', '.join(required)}")
        data = np.loadtxt(
            source, delimiter=",", usecols=tuple(columns.index(name) for name in required),
            ndmin=2,
        )
    if len(data) < 4:
        raise ValueError(f"{path}: at least four samples are required")
    if not np.isfinite(data).all():
        raise ValueError(f"{path}: non-finite values in CSV")
    indices, times, samples = data.T
    if not np.all(np.diff(indices) == 1):
        raise ValueError(f"{path}: missing or non-sequential sample indices")
    intervals = np.diff(times)
    period = (times[-1] - times[0]) / (len(times) - 1)
    if period <= 0 or not np.allclose(intervals, period, rtol=1e-5, atol=0.01):
        raise ValueError(f"{path}: timestamps are not evenly spaced")
    if np.any(samples < -(1 << 31)) or np.any(samples > (1 << 31) - 1):
        raise ValueError(f"{path}: samples exceed signed 32-bit range")
    return samples / float(1 << 31), 1e12 / period


def spectrum(samples: np.ndarray, sample_rate: float) -> tuple[np.ndarray, np.ndarray]:
    """Return one-sided, coherent-gain-corrected peak amplitude in dBFS."""
    n = len(samples)
    window = np.hanning(n + 1)[:-1]
    transform = np.fft.rfft((samples - np.mean(samples)) * window)
    amplitude = np.abs(transform) / np.sum(window)
    amplitude[1:] *= 2.0
    if n % 2 == 0:
        amplitude[-1] *= 0.5
    dbfs = 20 * np.log10(np.maximum(amplitude, 1e-15))
    return np.fft.rfftfreq(n, d=1.0 / sample_rate), dbfs


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("matched", type=Path, help="matched-rate audio CSV")
    parser.add_argument("offset", type=Path, help="offset-rate audio CSV")
    parser.add_argument("--start", type=float, default=0.0,
                        help="seconds to skip from the start of each capture")
    parser.add_argument("--duration", type=float,
                        help="seconds to analyze after --start (default: remainder)")
    parser.add_argument("--zoom", type=float, nargs=2, default=(950.0, 1050.0),
                        metavar=("LOW_HZ", "HIGH_HZ"), help="tone-detail frequency range")
    parser.add_argument("--min-frequency", type=float, default=20.0,
                        help="lower frequency of the audio-band plot (Hz; default: 20)")
    parser.add_argument("--max-frequency", type=float, default=20000.0,
                        help="upper frequency of the audio-band plot (Hz)")
    parser.add_argument("--floor", type=float, default=-160.0,
                        help="lower plot limit in dBFS")
    parser.add_argument("--save", type=Path, help="save the figure to this path")
    parser.add_argument("--no-show", action="store_true", help="do not open a plot window")
    args = parser.parse_args()

    if (not np.isfinite(args.start) or args.start < 0 or
            (args.duration is not None and
             (not np.isfinite(args.duration) or args.duration <= 0)) or
            not np.isfinite(args.zoom).all() or args.zoom[0] <= 0 or
            args.zoom[0] >= args.zoom[1] or
            not np.isfinite(args.min_frequency) or args.min_frequency <= 0 or
            not np.isfinite(args.max_frequency) or args.max_frequency <= args.min_frequency or
            not np.isfinite(args.floor) or args.floor >= 0):
        parser.error("invalid time, frequency, or plot range")

    fig, axes = plt.subplots(2, 1, figsize=(12, 9), constrained_layout=True)
    for path, label in ((args.matched, "Matched"), (args.offset, "Offset")):
        samples, sample_rate = load_capture(path)
        first = round(args.start * sample_rate)
        last = len(samples) if args.duration is None else first + round(args.duration * sample_rate)
        if first >= len(samples) or last > len(samples) or last - first < 4:
            parser.error(f"{path}: requested analysis interval is outside the capture or too short")
        samples = samples[first:last]
        frequencies, levels = spectrum(samples, sample_rate)
        for ax in axes:
            ax.plot(frequencies[1:], levels[1:], linewidth=0.7, label=label)
        print(f"{label}: {path}, {len(samples):,} samples, "
              f"Fs={sample_rate:.6f} Hz, bin spacing={sample_rate / len(samples):.6f} Hz")
    axes[0].set_xlim(args.min_frequency, args.max_frequency)
    axes[0].set_title("ASRC output spectrum: audio band")
    axes[1].set_xlim(*args.zoom)
    axes[1].set_title("Detail around the 1 kHz tone")
    for ax in axes:
        ax.set_xscale("log")
        ax.set_ylim(args.floor, 5)
        ax.set_xlabel("Frequency (Hz)")
        ax.set_ylabel("Peak amplitude (dBFS)")
        ax.grid(True, alpha=0.3)
        ax.legend()
    if args.save:
        fig.savefig(args.save, dpi=150)
        print(f"Saved {args.save}")
    if not args.no_show:
        plt.show()
    plt.close(fig)


if __name__ == "__main__":
    main()
