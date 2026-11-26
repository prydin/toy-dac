import unittest

import numpy as np

from interpolation_filter import MAX_SAMPLE, SCALE, interpolate


def integer_reference(samples, stages=3, clip=True):
    """Zero-stuff then convolve with the full prototype, independently of RTL."""
    coefficients = [-960, 0, 4258, 0, -18003, 0, 80241, 131072,
                    80241, 0, -18003, 0, 4258, 0, -960]
    current = list(samples)
    for _ in range(stages):
        upsampled = [value for sample in current for value in (int(sample), 0)]
        output = []
        for index in range(len(upsampled)):
            total = sum(coefficient * upsampled[index - tap]
                        for tap, coefficient in enumerate(coefficients)
                        if index >= tap)
            rounded = (total + (1 << 16)) >> 17
            output.append(max(-SCALE, min(MAX_SAMPLE, rounded)) if clip else rounded)
        current = output
    return np.array(current, dtype=np.int64)


class InterpolationTests(unittest.TestCase):
    def test_selectable_cascade_and_clipping(self):
        samples = np.array([-SCALE, MAX_SAMPLE, -SCALE, MAX_SAMPLE,
                            MAX_SAMPLE, -SCALE, MAX_SAMPLE, -SCALE] + [0] * 16)
        for stages in (1, 2, 3, 4):
            for clip in (False, True):
                with self.subTest(stages=stages, clip=clip):
                    output = interpolate(samples / SCALE, clip=clip, stages=stages)
                    self.assertEqual(len(output), len(samples) * 2**stages)
                    np.testing.assert_array_equal(
                        output * SCALE, integer_reference(samples, stages, clip)
                    )
                    self.assertEqual(interpolate([], stages=stages).shape, (0,))
                    if not clip:
                        self.assertGreater(np.max(output), 1.5)
        np.testing.assert_array_equal(
            interpolate(samples / SCALE), interpolate(samples / SCALE, stages=3)
        )

    def test_invalid_stage_count(self):
        for stages in (0, -1, 1.5, True, "3", None):
            with self.subTest(stages=stages):
                with self.assertRaisesRegex(ValueError, "positive integer"):
                    interpolate([], stages=stages)

    def test_matches_fixed_point_reference(self):
        rng = np.random.default_rng(42)
        samples = rng.integers(-SCALE, SCALE, size=48, dtype=np.int64)
        samples[:4] = [-SCALE, MAX_SAMPLE, MAX_SAMPLE, -SCALE]
        actual = interpolate(samples / SCALE)
        np.testing.assert_array_equal(actual * SCALE, integer_reference(samples))

    def test_impulse_and_tail(self):
        samples = np.r_[0.5, np.zeros(32)]
        output = interpolate(samples)
        self.assertEqual(len(output), len(samples) * 8)
        self.assertNotEqual(output[0], 0)
        self.assertTrue(np.all(output[-8:] == 0))
        np.testing.assert_array_equal(
            output * SCALE, integer_reference([SCALE // 2] + [0] * 32)
        )

    def test_dc_and_empty_vector(self):
        output = interpolate(np.full(50, 0.25))
        np.testing.assert_array_equal(output[-80:], np.full(80, 0.25))
        self.assertEqual(interpolate([]).shape, (0,))

    def test_quarter_rate_pattern_rejects_interpolation_images(self):
        samples = np.tile([-0.5, -0.5, 0.5, 0.5], 64)
        output = interpolate(samples)[-32:]
        spectrum = np.abs(np.fft.rfft(output))
        fundamental = 2 * spectrum[1] / len(output)
        images = 2 * np.max(spectrum[2:]) / len(output)
        self.assertGreater(fundamental, 0.70)
        self.assertLess(fundamental, 0.73)
        self.assertLess(images, 0.005)

    def test_full_scale_and_reject_invalid_values(self):
        self.assertTrue(np.all(interpolate([1.0, -1.0]) <= MAX_SAMPLE / SCALE))
        for values in ([1.01], [-1.01], [float("nan")], [float("inf")],
                       [[0.0]], [1j]):
            with self.subTest(values=values):
                with self.assertRaises(ValueError):
                    interpolate(values)


if __name__ == "__main__":
    unittest.main()
