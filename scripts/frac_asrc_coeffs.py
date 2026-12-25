"""Polyphase coefficient generator for the fractional-phase ASRC.

Designs a single Kaiser-windowed-sinc lowpass prototype of length
PHASES * TAPS_PER_PHASE samples in the "dense" time grid (PHASES taps
per input sample), decomposes it into PHASES polyphase sub-filters,
quantises to 24-bit signed, and writes a `$readmemh`-friendly .mem
file with row-major layout plus a phase-0-shifted sentinel row at
the end.

Why one bank serves both 44.1 kHz and 48 kHz inputs
---------------------------------------------------
The polyphase filter operates on the input-sample timebase: the
fractional-phase ASRC reads h(t) where t is in units of input samples.
The cutoff target is Fs_in/2 (anti-image). In the dense-domain
(PHASES*Fs_in) that's normalised cutoff = 1/PHASES — independent of
Fs_in. So the same coefficient table works for any input rate, with
the step constant carrying the rate information.

Layout in the .mem file
-----------------------
The prototype is symmetric, so phase k equals phase (PHASES-1-k)
time-reversed and only phases 0..PHASES/2-1 are stored, plus one
sentinel row: ROWS = PHASES/2 + 1. Each row of TAPS coefficients is
split into a "lo" half (taps 0..HT-1) and a "hi" half (taps
HT..TAPS-1), HT = TAPS/2, and each ROM word packs the pair
{hi[c], lo[c]} = {tap HT+c, tap c} as 2*COEFF_BITS bits, one hex word
per line (12 hex digits for 24-bit coefficients):

  word r*HT + c  =  {row r tap HT+c, row r tap c}

  rows 0..PHASES/2-1 : phases 0..PHASES/2-1
  row  PHASES/2      : sentinel = phase 0 left-shifted by one tap

The RTL runs two MAC lanes (lane 0: taps 0..HT-1, lane 1: taps
HT..TAPS-1) so one word read serves both lanes. Phase p >= PHASES/2
reads row PHASES-1-p at column HT-1-c with the two halves swapped,
because reversing a row maps tap c onto tap TAPS-1-c.

The sentinel lets the lerp engine read phase i and phase i+1 without
a wrap-around branch when i = PHASES-1. The mathematically correct
neighbour for phase 255 is "phase 0 of the *next* input sample". When
applied to the SAME sample window [origin..origin-T+1] used by the
primary phase, this is equivalent to phase-0 coefficients with tap
indices shifted by +1 -- i.e. tap j of the sentinel is poly[0][j+1]
for j < T-1, and tap (T-1) is zero. Without this shift the lerp at
the wrap boundary blends two filters at the same window position and
introduces error proportional to alpha * input-slope (~-26 dBFS for
a half-FS 1 kHz tone), visible as periodic spurs in the output.

Passband and length
-------------------
cutoff_frac is the centre of the Kaiser transition band, as a fraction
of Fs_in/2. The full 20 kHz band at 44.1 kHz needs the response flat to
0.4535 Fs_in and >= ~100 dB rejection from 0.5465 Fs_in (the first
image of 20 kHz), a transition of only 0.093 Fs_in. 64 taps/phase
cannot do both (best Kaiser compromise is ~90 dB); 80 taps/phase with
cutoff_frac 0.99 is flat to 20 kHz within 0.001 dB with ~110 dB image
rejection, set by the Kaiser design; 24-bit coefficient quantisation is
far below that (18-bit coefficients limited it to ~104 dB). The older 64-tap, cutoff_frac 0.9 table was -7.7 dB at 20 kHz.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np


PHASES_DEFAULT = 256
TAPS_DEFAULT = 80
COEFF_BITS_DEFAULT = 24
# Kaiser beta target. With 80 taps/phase the transition centred at
# 0.99 * Fs_in/2 spans ~0.45..0.55 Fs_in; 110 dB sets the
# image rejection, well above the 24-bit quantisation floor.
ATTEN_DEFAULT_DB = 110.0
# Transition-band centre as a fraction of Fs_in/2 (see "Passband and
# length" above). Not the passband edge.
CUTOFF_FRAC_DEFAULT = 0.99
# Audio band used for verification: 20 kHz at the lowest input rate.
AUDIO_BAND_HZ = 20_000.0
FS_IN_MIN_HZ = 44_100.0


# ---------------------------------------------------------------------------
# Filter design
# ---------------------------------------------------------------------------

def kaiser_beta(attenuation_db: float) -> float:
    """Kaiser window beta for desired stopband attenuation."""
    if attenuation_db > 50:
        return 0.1102 * (attenuation_db - 8.7)
    if attenuation_db >= 21:
        return 0.5842 * (attenuation_db - 21) ** 0.4 + 0.07886 * (attenuation_db - 21)
    return 0.0


def design_prototype(phases: int, taps_per_phase: int,
                     attenuation_db: float,
                     cutoff_frac: float = 1.0) -> np.ndarray:
    """Design the dense-domain lowpass prototype.

    Parameters
    ----------
    phases : int
        Number of polyphase phases (= dense-rate / input-rate).
    taps_per_phase : int
        Filter taps per output sample after polyphase decomposition.
    attenuation_db : float
        Target stopband attenuation (drives the Kaiser beta).
    cutoff_frac : float
        Cutoff as a fraction of Fs_in/2, default 1.0 (cutoff = Fs_in/2).
        Use slightly below 1.0 (e.g. 0.91 for 20 kHz / 22.05 kHz at 44.1k)
        if you want a guard band before the image edge.

    Returns
    -------
    h : np.ndarray, shape (phases * taps_per_phase,)
        Floating-point prototype, normalised so each polyphase phase
        has unity DC gain (sum-to-1 per phase).
    """
    n_total = phases * taps_per_phase
    beta = kaiser_beta(attenuation_db)
    window = np.kaiser(n_total, beta)

    # Cutoff in normalised dense-Nyquist units. Fs_in/2 maps to 1/phases.
    fc = cutoff_frac / phases
    n = np.arange(n_total)
    mid = (n_total - 1) / 2.0
    arg = fc * (n - mid)
    h = np.where(arg == 0.0, fc, np.sin(np.pi * arg) / (np.pi * arg))
    h *= window

    # Per-phase normalisation: each polyphase row should have unity DC
    # gain so that the resampled output preserves signal level.
    # Sum of all dense taps = phases * (per-phase DC gain), so:
    h *= phases / np.sum(h)
    return h


def polyphase_decompose(h: np.ndarray, phases: int) -> np.ndarray:
    """Reshape a dense prototype into shape (phases, taps_per_phase).

    Phase k's k-th tap is h[k + j*phases] for j = 0..taps_per_phase-1.

    Convention: row k is the FIR applied at phase k. Tap 0 is the
    most-recent input sample, tap (taps-1) the oldest.
    """
    taps_per_phase = len(h) // phases
    # h is laid out [phase0_tap0, phase1_tap0, ..., phaseL-1_tap0,
    #                phase0_tap1, phase1_tap1, ...]
    # Reshape (taps, phases) then transpose to (phases, taps).
    return h[: phases * taps_per_phase].reshape(taps_per_phase, phases).T


# ---------------------------------------------------------------------------
# Quantisation
# ---------------------------------------------------------------------------

def quantise(banks: np.ndarray, coeff_bits: int) -> np.ndarray:
    """Scale and round float coefficients to signed two's-complement ints.

    Scale is chosen so that each polyphase phase (which has unity DC
    gain in the float domain) sums to exactly 2^(B-1) in fixed-point.
    The DUT's right-shift by COEFF_W-1 then maps a unity DC input back
    to unity DC output. Peak coefficients land at ~0.9 * 2^(B-1), so we
    give up ~10% headroom in exchange for a hardware-exact unity DC
    gain (no per-channel multiplier needed downstream).
    """
    if banks.size == 0 or np.max(np.abs(banks)) == 0:
        return np.zeros_like(banks, dtype=np.int64)
    scale = float(1 << (coeff_bits - 1))
    q = np.round(banks * scale).astype(np.int64)
    lo, hi = -(2 ** (coeff_bits - 1)), 2 ** (coeff_bits - 1) - 1
    return np.clip(q, lo, hi)


def to_twos_complement_hex(value: int, bits: int) -> str:
    """Format a signed integer as a fixed-width unsigned hex string."""
    if value < 0:
        value = (1 << bits) + value
    nibbles = (bits + 3) // 4
    return f"{value:0{nibbles}x}"


# ---------------------------------------------------------------------------
# .mem file emission
# ---------------------------------------------------------------------------

def pack_rows(banks_q: np.ndarray) -> np.ndarray:
    """Build the stored rows: phases 0..PHASES/2-1 plus the sentinel.

    Checks that the quantised bank is exactly mirror-symmetric
    (phase k == phase PHASES-1-k reversed), which the RTL relies on.
    """
    phases, taps = banks_q.shape
    if phases % 2 or taps % 2:
        raise ValueError("phases and taps must both be even")
    mirrored = banks_q[::-1, ::-1]
    if not np.array_equal(banks_q, mirrored):
        bad = int(np.count_nonzero(banks_q != mirrored))
        raise ValueError(f"quantised bank is not mirror-symmetric ({bad} coefficients differ)")
    sentinel = np.zeros((1, taps), dtype=banks_q.dtype)
    sentinel[0, :taps - 1] = banks_q[0, 1:taps]      # left-shift phase 0 by one tap
    return np.concatenate([banks_q[: phases // 2], sentinel], axis=0)


def unpack_rows(rows: np.ndarray) -> np.ndarray:
    """Inverse of pack_rows: full (PHASES+1, TAPS) bank, sentinel last."""
    half = rows.shape[0] - 1
    lower = rows[:half]
    return np.concatenate([lower, lower[::-1, ::-1], rows[half:]], axis=0)


def mem_words(rows: np.ndarray, coeff_bits: int) -> list[int]:
    """Pack each row as HT words {tap HT+c, tap c}."""
    taps = rows.shape[1]
    ht = taps // 2
    mask = (1 << coeff_bits) - 1
    words = []
    for row in rows:
        for c in range(ht):
            words.append(((int(row[ht + c]) & mask) << coeff_bits) | (int(row[c]) & mask))
    return words


def read_mem(path: Path, taps: int, coeff_bits: int) -> np.ndarray:
    """Read a .mem file back into stored rows (signed ints)."""
    words = [int(line, 16) for line in path.read_text().splitlines()
             if line.strip() and not line.startswith("//")]
    ht = taps // 2
    mask = (1 << coeff_bits) - 1

    def sx(v: int) -> int:
        return v - (1 << coeff_bits) if v >> (coeff_bits - 1) else v

    rows = np.zeros((len(words) // ht, taps), dtype=np.int64)
    for i, w in enumerate(words):
        r, c = divmod(i, ht)
        rows[r, c] = sx(w & mask)
        rows[r, ht + c] = sx((w >> coeff_bits) & mask)
    return rows


def write_mem(path: Path, banks_q: np.ndarray, coeff_bits: int,
              header_lines: list[str]) -> None:
    """Emit the packed half-bank as a $readmemh-compatible .mem file."""
    phases, taps = banks_q.shape
    rows = pack_rows(banks_q)
    words = mem_words(rows, coeff_bits)
    nibbles = (2 * coeff_bits + 3) // 4
    ht = taps // 2

    with path.open("w") as f:
        for line in header_lines:
            f.write(f"// {line}\n")
        f.write(f"// Phases: {phases} (rows 0..{phases // 2 - 1} stored, "
                f"{phases // 2}..{phases - 1} mirrored, row {phases // 2} = sentinel), "
                f"taps/phase: {taps}, coeff width: {coeff_bits} bits signed\n")
        f.write(f"// Word = {{tap {ht}+c, tap c}}, {2 * coeff_bits} bits; "
                f"total words: {len(words)}\n")
        for r in range(rows.shape[0]):
            f.write(f"// --- row {r}"
                    f"{' (sentinel = phase 0 shifted)' if r == phases // 2 else ''} ---\n")
            for w in words[r * ht:(r + 1) * ht]:
                f.write(f"{w:0{nibbles}x}\n")


# ---------------------------------------------------------------------------
# Verification (Python golden model)
# ---------------------------------------------------------------------------

def verify_passband_stopband(banks_q: np.ndarray, coeff_bits: int,
                             fs_in: float = FS_IN_MIN_HZ,
                             f_pass: float = AUDIO_BAND_HZ) -> dict:
    """Measure the as-built response of the quantised bank.

    Rebuilds the dense prototype from the quantised polyphase bank and
    applies the sinc^2 of the linear phase blend, so the numbers are
    the continuous interpolation kernel the RTL implements. Frequencies
    below are in units of Fs_in.

      passband : 0 .. f_pass/fs_in  (0.4535 for 20 kHz at 44.1 kHz)
      images   : k*Fs_in +- f for f in the passband, k >= 1, up to
                 the dense rate; these are what the filter must reject.
    """
    phases, taps = banks_q.shape
    hq = banks_q.T.reshape(-1).astype(np.float64)    # back to dense order
    n_fft = 1 << 22
    H = np.abs(np.fft.rfft(hq, n_fft))
    f = np.arange(H.size) * (phases / n_fft)
    mag = H * np.sinc(f / phases) ** 2 / H[0]
    db = 20.0 * np.log10(np.maximum(mag, 1e-30))

    fp = f_pass / fs_in
    pb = f <= fp
    img = (f >= 1.0 - fp) & (np.abs(f - np.round(f)) <= fp)
    return {
        "passband_edge": fp,
        "passband_ripple_db": float(db[pb].max() - db[pb].min()),
        "gain_at_edge_db": float(db[np.argmin(np.abs(f - fp))]),
        "image_rejection_db": float(-db[img].max()),
        "quant_noise_floor_dbfs": -(6.02 * (coeff_bits - 1) + 1.76),
    }


def simulate_resample(rows: np.ndarray, coeff_bits: int,
                      step: int, n_in: int, sig_freq_norm: float,
                      amplitude: float = 0.5) -> np.ndarray:
    """Polyphase + lerp resampling of a sine, using the RTL arithmetic.

    rows: the stored rows from pack_rows/read_mem (mirrored phases are
    expanded here the way the RTL maps them). Alpha is 16 bits with
    round-half-up, matching fractional_asrc.v. The sample path is float,
    so this measures the coefficients, not datapath rounding.

    sig_freq_norm: input frequency as fraction of Fs_in (0..0.5).
    step: phase-accumulator step (Q0.32, 2^32 = one input sample).
    Returns the resampled output, normalised so unity gain gives the
    input amplitude.
    """
    full = unpack_rows(rows)                          # (phases+1, taps)
    phases, taps = full.shape[0] - 1, full.shape[1]
    x = amplitude * np.sin(2.0 * np.pi * sig_freq_norm * np.arange(n_in))
    scale = float(1 << (coeff_bits - 1))

    out = []
    phase_acc = 0
    rptr = taps - 1
    while rptr + 1 < n_in:
        idx = phase_acc >> 24
        alpha = (phase_acc >> 8) & 0xFFFF
        c0 = full[idx]
        c1 = full[idx + 1]
        blended = c0 + (((c1 - c0) * alpha + (1 << 15)) >> 16)
        window = x[rptr - taps + 1: rptr + 1][::-1]
        out.append(float(np.dot(window, blended)) / scale)
        phase_acc += step
        rptr += phase_acc >> 32
        phase_acc &= 0xFFFFFFFF
    return np.asarray(out)


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

DEFAULT_OUT = Path(__file__).resolve().parent.parent / "fpga" / "toy-dac" / "src" / "rtl" / "frac_asrc.mem"


def tone_check(rows: np.ndarray, coeff_bits: int, f_hz: float,
               fs_in: float = FS_IN_MIN_HZ, ratio: int = 8) -> tuple[float, float]:
    """Gain (dB) at f_hz and worst spur (dBc) over 0..ratio/2 * fs_in."""
    step = (1 << 32) // ratio
    out = simulate_resample(rows, coeff_bits, step, n_in=8192 + rows.shape[1],
                            sig_freq_norm=f_hz / fs_in)
    n = len(out)
    t = np.arange(n) / (ratio * fs_in)
    win = np.kaiser(n, 20.0)   # ~-150 dB sidelobes
    ref = np.exp(-2j * np.pi * f_hz * t)
    amp = 2.0 * abs(np.sum(out * win * ref)) / np.sum(win)
    spec = np.abs(np.fft.rfft(out * win))
    spec_db = 20.0 * np.log10(np.maximum(spec, 1e-30) / spec.max())
    peak = int(np.argmax(spec))
    mask = np.ones_like(spec_db, dtype=bool)
    mask[max(0, peak - 24): peak + 25] = False
    return 20.0 * np.log10(amp / 0.5), float(spec_db[mask].max())


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--phases", type=int, default=PHASES_DEFAULT)
    parser.add_argument("--taps", type=int, default=TAPS_DEFAULT)
    parser.add_argument("--bits", type=int, default=COEFF_BITS_DEFAULT,
                        help="Coefficient bit width (signed)")
    parser.add_argument("--atten", type=float, default=ATTEN_DEFAULT_DB,
                        help="Kaiser design attenuation in dB")
    parser.add_argument("--cutoff-frac", type=float, default=CUTOFF_FRAC_DEFAULT,
                        help="Transition-band centre as fraction of Fs_in/2 "
                             f"(default {CUTOFF_FRAC_DEFAULT})")
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT,
                        help="Output .mem path")
    parser.add_argument("--verify", action="store_true",
                        help="Run the resampling golden model and report metrics")
    parser.add_argument("--quiet", action="store_true")
    args = parser.parse_args(argv)

    h = design_prototype(args.phases, args.taps, args.atten, args.cutoff_frac)
    banks = polyphase_decompose(h, args.phases)
    banks_q = quantise(banks, args.bits)

    m = verify_passband_stopband(banks_q, args.bits)

    header = [
        "Fractional-phase ASRC polyphase coefficients",
        "Generated by scripts/frac_asrc_coeffs.py",
        "Layout: symmetric half bank + sentinel, two taps per word (see script docstring)",
        f"Cutoff (transition centre, frac of Fs_in/2): {args.cutoff_frac}",
        f"Kaiser design attenuation: {args.atten} dB",
        f"Passband 0..{m['passband_edge']:.4f} Fs_in (20 kHz at 44.1 kHz): "
        f"ripple {m['passband_ripple_db']:.4f} dB, gain at edge {m['gain_at_edge_db']:.4f} dB",
        f"Image rejection (k*Fs_in +- passband, incl. lerp): {m['image_rejection_db']:.1f} dB",
        f"Quantisation noise floor estimate: {m['quant_noise_floor_dbfs']:.2f} dBFS",
    ]

    args.out.parent.mkdir(parents=True, exist_ok=True)
    write_mem(args.out, banks_q, args.bits, header)

    # The file must read back to the same bank the RTL is meant to see.
    rows = read_mem(args.out, args.taps, args.bits)
    full = unpack_rows(rows)
    if not np.array_equal(full[:args.phases], banks_q):
        raise SystemExit("read-back of the .mem file does not match the bank")

    if not args.quiet:
        print(f"wrote {args.out}")
        for line in header:
            print(f"  {line}")

    if args.verify:
        print("Resampling check (44.1 kHz in, 8x out, -6 dBFS tone):")
        for f_hz in (1_000.0, 10_000.0, 18_000.0, 20_000.0):
            gain, spur = tone_check(rows, args.bits, f_hz)
            print(f"  {f_hz / 1000:5.1f} kHz: gain {gain:+.4f} dB, "
                  f"worst spur {spur:.1f} dBc")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
