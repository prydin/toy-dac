"""Floating-point model of the FPGA's three-stage halfband interpolator."""

import numpy as np
from numpy.typing import ArrayLike
from scipy.signal import lfilter


SCALE = 1 << 31
MIN_SAMPLE = -SCALE
MAX_SAMPLE = SCALE - 1
HALFBAND = np.array(
    [-960, 0, 4258, 0, -18003, 0, 80241, 131072,
     80241, 0, -18003, 0, 4258, 0, -960],
    dtype=np.float64,
) / (1 << 17)


def quantize_and_clamp(samples: np.ndarray, clip: bool = True) -> tuple[np.ndarray, np.ndarray]:
    """Approximate the RTL's round-half-up and signed 32-bit saturation."""
    rounded = np.floor(samples * SCALE + 0.5)
    clipped = (rounded < MIN_SAMPLE) | (rounded > MAX_SAMPLE)
    if clip:
        return np.clip(rounded, MIN_SAMPLE, MAX_SAMPLE) / SCALE, clipped
    return rounded / SCALE, clipped


class Halfband:
    def __init__(self, channels: int):
        self.state = np.zeros((len(HALFBAND[::2]) - 1, channels))
        self.history = np.zeros((3, channels))

    def process(self, samples: np.ndarray, clip: bool = True) -> tuple[np.ndarray, np.ndarray]:
        even, self.state = lfilter(HALFBAND[::2], [1.0], samples, axis=0, zi=self.state)
        even, clipped = quantize_and_clamp(even, clip=clip)
        delayed = np.concatenate((self.history, samples), axis=0)
        odd = delayed[:len(samples)]
        self.history = delayed[-3:].copy()
        out = np.empty((len(samples) * 2, samples.shape[1]))
        flags = np.zeros(out.shape, dtype=bool)
        out[0::2], out[1::2] = even, odd
        flags[0::2] = clipped
        return out, flags


def interpolate(samples: ArrayLike, clip: bool = True, stages: int = 3) -> np.ndarray:
    """Return a vector interpolated by 2**stages (default: three stages, 8x).

    Inputs are finite normalized samples in [-1, 1], quantized to signed
    32-bit; +1 maps to the largest positive value. The filter starts with
    zero history and returns exactly 2**stages samples per input sample.
    stages must be a positive integer. Append zeros to capture the tail.
    Each stage rounds and, if clip=True, saturates as in the RTL. clip=False
    preserves overshoots through every stage. Arithmetic is not bit-exact.
    This models the halfbands only, not the preceding fractional ASRC.
    """
    if isinstance(stages, (bool, np.bool_)) or not isinstance(stages, (int, np.integer)) or stages < 1:
        raise ValueError("stages must be a positive integer")
    values = np.asarray(samples)
    if values.ndim != 1 or np.iscomplexobj(values):
        raise ValueError("samples must be a one-dimensional real vector")
    values = np.asarray(values, dtype=np.float64)
    if not np.all(np.isfinite(values)) or np.any(np.abs(values) > 1.0):
        raise ValueError("samples must be finite and in the range [-1, 1]")
    if values.size == 0:
        return np.empty(0, dtype=np.float64)

    values, _ = quantize_and_clamp(values)
    output = values[:, np.newaxis]
    for _ in range(stages):
        output, _ = Halfband(1).process(output, clip=clip)
    return output[:, 0]

if __name__ == "__main__":

    input_vector = np.sign(HALFBAND)
    input_vector = np.append(input_vector, np.sign(HALFBAND))

    worst_case = True
    stages = 3
    if worst_case:
        pattern = np.sign(HALFBAND[::2])[::-1]
        # [-1, +1, -1, +1, +1, -1, +1, -1]

        input_vector = np.r_[pattern, np.zeros(16)]
    else:
        input_vector = np.array(
            [MIN_SAMPLE, MIN_SAMPLE, MAX_SAMPLE, MAX_SAMPLE] * 10,
            dtype=np.float64,
        ) / SCALE
    output_vector = interpolate(input_vector, clip=False, stages=stages)
    print(output_vector)

    input_positions = np.arange(len(input_vector)) * 2**stages
    plt.figure(figsize=(10, 4))
    plt.subplot(2, 1, 1)
    plt.bar(input_positions, input_vector, width=0.8, label="Input")
    plt.axhline(0, color="red", linewidth=1)
    plt.legend()
    plt.subplot(2, 1, 2)
    plt.bar(np.arange(len(output_vector)), output_vector, width=0.8, label="Output")
    plt.axhline(0, color="red", linewidth=1)
    plt.legend()
    plt.show()
