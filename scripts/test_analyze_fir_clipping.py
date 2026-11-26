import contextlib
import io
import tempfile
import unittest
from pathlib import Path

import numpy as np
import soundfile as sf

from analyze_fir_clipping import (
    ClipStats, FIRAnalyzer, Halfband, MAX_SAMPLE, SCALE, TAIL_FRAMES,
    analyze_file, load_coefficients, quantize_and_clamp,
)


class ClipStatsTests(unittest.TestCase):
    def test_streaks_across_blocks(self):
        stats = ClipStats()
        for mask in ([False, True, True], [True, True], [True, False, True], [False]):
            stats.update(np.array(mask))
        self.assertEqual((stats.total, stats.clipped, stats.longest, stats.trailing),
                         (9, 6, 5, 0))
        self.assertAlmostEqual(stats.percent, 100 * 6 / 9)

    def test_signed_rails_and_rounding(self):
        values = np.array([[-1.0], [MAX_SAMPLE / SCALE], [1.0],
                           [-1.0 - 1 / SCALE]])
        out, clipped = quantize_and_clamp(values)
        np.testing.assert_array_equal(clipped[:, 0], [False, False, True, True])
        np.testing.assert_array_equal(out[:, 0], [-1, MAX_SAMPLE / SCALE,
                                                 MAX_SAMPLE / SCALE, -1])


class FilterTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.coefficients = load_coefficients()

    def test_halfband_even_and_delayed_odd(self):
        x = np.zeros((30, 1))
        x[0, 0] = 0.5
        out, flags = Halfband(1).process(x)
        self.assertFalse(flags.any())
        self.assertEqual(out[7, 0], 0.5)
        self.assertAlmostEqual(out[0, 0], -960 / (1 << 17) * 0.5, places=9)
        self.assertAlmostEqual(out[6, 0], 80241 / (1 << 17) * 0.5, places=9)
        self.assertTrue(np.all(out[1:7:2] == 0))

    def test_periodic_pattern_matches_rtl_counts(self):
        n = np.arange(706)
        samples = np.where(n % 4 < 2, MAX_SAMPLE / SCALE, -MAX_SAMPLE / SCALE)
        # XSim's 450-input-frame window reported these counts on each
        # stage's filtered branch for the steady-state 12 kHz pattern.
        expected = {
            0: (1800, 1125, 1350, 2025),
            1: (1575, 900, 900, 900),
            2: (1125, 450, 900, 1125),
        }
        for attenuation, counts in expected.items():
            analyzer = FIRAnalyzer(1, self.coefficients)
            samples_at_gain = (samples * 10 ** (-attenuation / 20))[:, None]
            analyzer.process(samples_at_gain[:256])
            analyzer.stats = [[ClipStats()] for _ in range(4)]
            analyzer.process(samples_at_gain[256:])
            self.assertEqual(tuple(stage[0].clipped for stage in analyzer.stats), counts)
            self.assertEqual(tuple(stage[0].total for stage in analyzer.stats),
                             (3600, 7200, 14400, 28800))

    def test_dc_and_channel_polarity_match_rtl_counts(self):
        samples = np.tile([MAX_SAMPLE / SCALE, -1.0], (750, 1))
        analyzer = FIRAnalyzer(2, self.coefficients)
        analyzer.process(samples[:300])
        analyzer.stats = [[ClipStats(), ClipStats()] for _ in range(4)]
        analyzer.process(samples[300:])
        self.assertEqual([(stage[0].clipped, stage[1].clipped) for stage in analyzer.stats],
                         [(2250, 2250), (1800, 1800), (2700, 2700), (3600, 3600)])

    def test_step_matches_rtl_counts(self):
        samples = np.where(np.arange(750) < 400, MAX_SAMPLE / SCALE, -1.0)
        expected = {
            0: (2185, 1684, 2504, 3338),
            1: (12, 6, 8, 12),
            2: (0, 0, 0, 0),
        }
        for attenuation, counts in expected.items():
            analyzer = FIRAnalyzer(1, self.coefficients)
            samples_at_gain = (samples * 10 ** (-attenuation / 20))[:, None]
            analyzer.process(samples_at_gain[:172])
            analyzer.stats = [[ClipStats()] for _ in range(4)]
            analyzer.process(samples_at_gain[172:622])
            self.assertEqual(tuple(stage[0].clipped for stage in analyzer.stats), counts)

    def test_chunking_preserves_counts_and_streaks(self):
        rng = np.random.default_rng(42)
        samples = rng.uniform(-0.99, 0.99, (321, 2))
        whole = FIRAnalyzer(2, self.coefficients, phase=17)
        chunks = FIRAnalyzer(2, self.coefficients, phase=17)
        whole.process(samples)
        for start in range(0, len(samples), 23):
            chunks.process(samples[start:start + 23])
        self.assertEqual(whole.stats, chunks.stats)

    def test_tail_drains_all_filter_history(self):
        analyzer = FIRAnalyzer(1, self.coefficients)
        analyzer.process(np.array([[0.75]]))
        analyzer.process(np.zeros((TAIL_FRAMES, 1)))
        self.assertFalse(np.any(analyzer.fractional.state))
        for halfband in analyzer.halfbands:
            self.assertFalse(np.any(halfband.state))
            self.assertFalse(np.any(halfband.history))


class AudioFileTests(unittest.TestCase):
    def test_wav_and_flac_and_tail(self):
        samples = np.tile([0.3, -0.3], (160, 1))
        with tempfile.TemporaryDirectory() as directory:
            for name in ("test.wav", "test.flac"):
                path = Path(directory) / name
                sf.write(path, samples, 48000, subtype="PCM_24")
                with contextlib.redirect_stdout(io.StringIO()):
                    analyzer, rate = analyze_file(path, 0, 0, 31)
                self.assertEqual(rate, 48000)
                self.assertEqual(analyzer.stats[0][0].total, (160 + TAIL_FRAMES) * 8)
                self.assertEqual(analyzer.stats[3][1].total, (160 + TAIL_FRAMES) * 64)
                self.assertTrue(all(stat.clipped == 0 for stage in analyzer.stats for stat in stage))

    def test_rejects_bad_audio_and_arguments(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "test.wav"
            sf.write(path, np.zeros(20), 96000)
            with contextlib.redirect_stdout(io.StringIO()):
                with self.assertRaisesRegex(ValueError, "unsupported sample rate"):
                    analyze_file(path, 0, 0, 10)
            sf.write(path, np.array([0.0, 1.1]), 48000, subtype="FLOAT")
            with contextlib.redirect_stdout(io.StringIO()):
                with self.assertRaisesRegex(ValueError, "out-of-range"):
                    analyze_file(path, 0, 0, 10)
                with self.assertRaisesRegex(ValueError, "attenuation"):
                    analyze_file(path, float("nan"), 0, 10)
                with self.assertRaisesRegex(ValueError, "block size"):
                    analyze_file(path, 0, 0, 0)


if __name__ == "__main__":
    unittest.main()
