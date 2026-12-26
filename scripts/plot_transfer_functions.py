"""Plot magnitude and phase of the ASRC and halfband upsampler filters.

    python scripts/plot_transfer_functions.py              # show the figures
    python scripts/plot_transfer_functions.py --save out   # write PNGs to out/
    python scripts/plot_transfer_functions.py --fs 48000

The coefficients are read from the RTL sources (frac_asrc.mem and
halfband_up2.v), so the plots follow whatever is checked out.

ASRC:      the continuous-time kernel, i.e. the 256-phase bank including the
           linear blend between phases. Input rate fs, output rate 8 fs.
Upsampler: the three x2 halfband stages and their cascade, 8 fs to 64 fs.

These are ideal linear responses of the quantised coefficients. The phase
includes the FIR group delay but not ring buffer or pipeline latency.

A third figure shows the ASRC in the time domain: its impulse response, and
the pre/post-echo caused by passband ripple. The echo is the inverse FFT of
the response error A(f) - A(0) over 0..20 kHz, relative to the peak of an
ideal 0..20 kHz impulse.
"""

import argparse
import re
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

RTL = Path(__file__).resolve().parent.parent / "fpga" / "toy-dac" / "src" / "rtl"
AUDIO_HZ = 20_000
SCALE = 1 << 17             # halfband coefficients are Q1.17

INK, MUTED, GRID = "#191919", "#666666", "#e4e4e4"
COLORS = ["#257de0", "#f47230", "#00b894"]


def signed(v, bits):
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


def load_asrc(path):
    """Return (dense prototype, phases) from either frac_asrc.mem layout."""
    text = path.read_text(encoding="utf-8")
    phases = int(re.search(r"Phases: (\d+)", text)[1])
    taps = int(re.search(r"taps/phase: (\d+)", text)[1])
    bits = int(re.search(r"coeff width: (\d+)", text)[1])
    words = [s for s in text.splitlines() if s and not s.startswith("//")]
    values = [int(s, 16) for s in words]
    if len(words[0]) > (bits + 3) // 4:       # packed {tap HT+c, tap c}, first half of the phases
        lo = np.array([signed(v, bits) for v in values]).reshape(-1, taps // 2)
        hi = np.array([signed(v >> bits, bits) for v in values]).reshape(-1, taps // 2)
        half = np.hstack([lo, hi])[:phases // 2]
        bank = np.vstack([half, half[::-1, ::-1]])
    else:                       # one coefficient per word, all phases
        bank = np.array([signed(v, bits) for v in values]).reshape(-1, taps)[:phases]
    return bank.T.ravel() / (1 << (bits - 1)), phases       # row k, tap j is h[k + j*phases]


def load_halfband(path):
    """Return the 15-tap halfband prototype from the RTL localparams."""
    found = re.findall(r"C([0246])\s*=\s*([+-]?)\s*\d+'sd(\d+)", path.read_text(encoding="utf-8"))
    c = {int(i): int(sign + value) for i, sign, value in found}
    h = np.zeros(15)
    for i in (0, 2, 4, 6):
        h[i] = h[14 - i] = c[i]
    h[7] = SCALE                # centre tap is a plain pass-through
    return h / SCALE


def response(h, rate, gain, fmax, nfft=1 << 21):
    """Frequency response of FIR h running at `rate`, from 0 to fmax."""
    n = int(fmax / rate * nfft) + 1
    return np.arange(n) * rate / nfft, np.fft.rfft(h, nfft)[:n] / gain


def db(H):
    return 20 * np.log10(np.maximum(np.abs(H), 1e-12))


def worst_image(f, H, rate):
    """Highest gain (dB) at k*rate +- 0..20 kHz, k >= 1."""
    images = (f > rate / 2) & (np.abs(f - rate * np.round(f / rate)) <= AUDIO_HZ)
    return db(H[images]).max()


def plot(title, curves, delay, fs, fmax_mag, fmax_phase, floor):
    """curves: [(name, f, H)]; the last one is the overall response."""
    fig, axes = plt.subplots(3, 1, figsize=(10, 11), layout="constrained")
    fig.suptitle(title, color=INK, fontsize=14)
    mag, zoom, phase = axes
    for i, (name, f, H) in enumerate(curves):
        overall = len(curves) > 1 and i == len(curves) - 1
        style = dict(color=INK if overall else COLORS[i], lw=2 if overall else 1.4, label=name)
        unwrapped = np.degrees(np.unwrap(np.angle(H)))
        for ax, fmax, y in ((mag, fmax_mag, db(H)), (zoom, fs / 2, db(H)),
                            (phase, fmax_phase, unwrapped)):
            keep = f <= fmax
            ax.plot(f[keep] / 1e3, y[keep], **style)

    f, H = curves[-1][1:]
    audio = f <= AUDIO_HZ
    # Fit the zoom to the audio band of all curves.
    levels = np.concatenate([db(Hc[fc <= AUDIO_HZ]) for _, fc, Hc in curves])
    pad = max(0.15 * np.ptp(levels), 5e-4)
    linear = -360 * f[audio] * delay
    deviation = np.abs(np.degrees(np.unwrap(np.angle(H[audio]))) - linear).max()

    mag.set(title="Magnitude", ylabel="dB", ylim=(floor, 10), xlim=(0, fmax_mag / 1e3))
    zoom.set(title="Magnitude, audio band", ylabel="dB", xlim=(0, fs / 2e3),
             ylim=(levels.min() - pad, levels.max() + pad))
    zoom.ticklabel_format(axis="y", useOffset=False)
    phase.set(title=f"Phase, unwrapped (overall delay {delay * 1e6:.2f} µs, "
                    f"within {max(deviation, 0.001):.3f}° of linear to 20 kHz)",
              ylabel="degrees", xlim=(0, fmax_phase / 1e3))
    for ax in axes:
        ax.set_xlabel("Frequency (kHz)")
        ax.axvspan(0, AUDIO_HZ / 1e3, color="#f3f3f3", lw=0, zorder=0)
        ax.grid(color=GRID, lw=0.8)
        ax.tick_params(colors=MUTED)
        ax.spines[["top", "right"]].set_visible(False)
        ax.set_axisbelow(True)
    if len(curves) > 1:
        fig.legend(*mag.get_legend_handles_labels(), loc="outside lower center",
                   ncols=len(curves), frameon=False)
    return fig


def plot_echo(title, f, H, delay, dense):
    """Impulse response and audio-band echo. f must span 0..dense/2."""
    A = (H * np.exp(2j * np.pi * f * delay)).real       # linear phase: real once centred
    error = np.where(f <= AUDIO_HZ, A - A[0], 0)
    impulse, echo = (np.fft.fftshift(np.fft.irfft(x)) for x in (A, error))
    ms = (np.arange(len(echo)) - len(echo) // 2) / dense * 1e3
    impulse_db = db(impulse / impulse.max())
    echo_db = db(echo / (2 * AUDIO_HZ / dense))

    before = np.flatnonzero(ms < -0.05)     # skip the main peak itself
    worst = before[np.argmax(echo_db[before])]

    fig, axes = plt.subplots(2, 1, figsize=(10, 8), sharex=True, layout="constrained")
    fig.suptitle(title, color=INK, fontsize=14)
    show = np.abs(ms) <= 1.2
    for ax, y, color, name in (
            (axes[0], impulse_db, COLORS[0], "Impulse response (ringing is at the cutoff frequency)"),
            (axes[1], echo_db, COLORS[1], "Echo from passband ripple, 0 to 20 kHz only")):
        ax.plot(ms[show], y[show], color=color, lw=1.4)
        ax.axvspan(-1.2, 0, color="#f3f3f3", lw=0, zorder=0)
        ax.set(title=name, ylabel="dB relative to main peak", ylim=(-180, 10), xlim=(-1.2, 1.2))
        ax.grid(color=GRID, lw=0.8)
        ax.tick_params(colors=MUTED, labelbottom=True)
        ax.spines[["top", "right"]].set_visible(False)
        ax.set_axisbelow(True)
        ax.set_xlabel("Time relative to main peak (ms); shaded = before")
    axes[1].annotate(f"{echo_db[worst]:.0f} dB at {ms[worst]:.2f} ms",
                     (ms[worst], echo_db[worst]), xytext=(0, 36), textcoords="offset points",
                     ha="center", color=INK, arrowprops=dict(arrowstyle="-", color=MUTED))
    print(f"Pre-echo:  {echo_db[worst]:.1f} dB at {ms[worst]:.2f} ms (0-20 kHz)")
    return fig


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--fs", type=float, default=44_100, help="input sample rate in Hz")
    ap.add_argument("--mem", type=Path, default=RTL / "frac_asrc.mem")
    ap.add_argument("--halfband", type=Path, default=RTL / "halfband_up2.v")
    ap.add_argument("--save", type=Path, metavar="DIR", help="write PNGs instead of showing")
    args = ap.parse_args()
    fs = args.fs

    # ASRC. Blending linearly between phases multiplies the response by sinc^2.
    h, phases = load_asrc(args.mem)
    dense = phases * fs
    f, H = response(h, dense, phases, dense / 2)
    H = H * np.sinc(f / dense) ** 2
    asrc_delay = (len(h) - 1) / 2 / dense
    asrc = plot(f"ASRC interpolator ({phases} phases × {len(h) // phases} taps), "
                f"fs = {fs / 1e3:g} kHz",
                [("ASRC", f, H)], asrc_delay, fs, 4 * fs, fs / 2, -140)
    edge = np.searchsorted(f, AUDIO_HZ)
    print(f"ASRC:      {db(H[edge]):+.4f} dB at 20 kHz, "
          f"worst image {worst_image(f, H, fs):.1f} dB, delay {asrc_delay * 1e6:.2f} us")
    echo = plot_echo(f"ASRC pre-echo ({phases} phases × {len(h) // phases} taps), "
                     f"fs = {fs / 1e3:g} kHz", f, H, asrc_delay, dense)

    # Upsampler. Every stage is evaluated on the common 0..32 fs axis.
    hb = load_halfband(args.halfband)
    curves, total, up_delay = [], 1, 0
    for rate in (16 * fs, 32 * fs, 64 * fs):
        stuffed = np.zeros(14 * round(64 * fs / rate) + 1)
        stuffed[::round(64 * fs / rate)] = hb   # H(z^n), periodic in its own rate
        f, H = response(stuffed, 64 * fs, 2, 32 * fs, 1 << 16)
        curves.append((f"to {rate / fs:.0f} fs", f, H))
        total = total * H
        up_delay += 7 / rate
    curves.append(("Cascade", f, total))
    up = plot(f"Halfband upsampler, 8 fs to 64 fs, fs = {fs / 1e3:g} kHz",
              curves, up_delay, fs, 32 * fs, 4 * fs, -140)
    print(f"Upsampler: {np.interp(AUDIO_HZ, f, db(total)):+.4f} dB at 20 kHz, "
          f"worst image {worst_image(f, total, 8 * fs):.1f} dB, delay {up_delay * 1e6:.2f} us")

    if args.save:
        args.save.mkdir(parents=True, exist_ok=True)
        asrc.savefig(args.save / "asrc_response.png", dpi=130)
        echo.savefig(args.save / "asrc_pre_echo.png", dpi=130)
        up.savefig(args.save / "upsampler_response.png", dpi=130)
    else:
        plt.show()


if __name__ == "__main__":
    main()
