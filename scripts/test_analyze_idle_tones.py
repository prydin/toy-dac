import unittest

import numpy as np

from analyze_idle_tones import analyze_sine, decimate_lp, power_spectrum_db


class IdleToneAnalysisTests(unittest.TestCase):
    def test_full_scale_sine_power(self):
        fs = 96000
        x = np.sin(2 * np.pi * 1000 * np.arange(fs) / fs)
        _, db = power_spectrum_db(x, fs)
        self.assertAlmostEqual(float(np.sum(10 ** (db / 10))), 1.0, places=10)

    def test_noise_power_normalization(self):
        x = np.random.default_rng(42).normal(0, 0.001, 1_000_000)
        _, db = power_spectrum_db(x, 96000)
        measured = float(np.sum(10 ** (db / 10)))
        self.assertLess(abs(10 * np.log10(measured / (2 * np.mean(x * x)))), 0.05)

    def test_sine_metrics_reject_noncoherent_leakage(self):
        fs = 96000
        t = np.arange(fs) / fs
        f, db = power_spectrum_db(0.5 * np.sin(2 * np.pi * 1000.5 * t), fs)
        self.assertIsNone(analyze_sine(f, db, fs, len(t)))
        f, db = power_spectrum_db(0.5 * np.sin(2 * np.pi * 1000 * t), fs)
        info = analyze_sine(f, db, fs, len(t))
        self.assertIsNotNone(info)
        self.assertAlmostEqual(info["fund_db"], -6.020599913, places=6)

    def test_decimator_rejects_switching_and_edges(self):
        fs = 12_288_000
        t = np.arange(524288) / fs
        low = 0.25 * np.sin(2 * np.pi * 1000 * t)
        high = np.cos(2 * np.pi * (fs / 2) * t)
        y = decimate_lp(low + high, 128)
        reference = decimate_lp(low, 128)
        self.assertLess(float(np.max(np.abs(y - reference))), 1e-8)
        self.assertLess(abs(float(np.max(np.abs(reference))) - 0.25), 0.001)
        dc = decimate_lp(np.ones_like(t), 128)
        self.assertLess(float(np.max(np.abs(dc - 1))), 1e-8)

    def test_invalid_decimation(self):
        for factor in (0, -1, 3):
            with self.assertRaises(ValueError):
                decimate_lp(np.zeros(100), factor)
        with self.assertRaises(ValueError):
            decimate_lp(np.zeros(100), 128)

    def test_ultrasonic_alias_rejection(self):
        fs = 12_288_000
        t = np.arange(524288) / fs
        for frequency in (86000, 106000, 758000, 3000000):
            x = np.cos(2 * np.pi * frequency * t)
            y = decimate_lp(x, 128)
            _, db = power_spectrum_db(y, fs / 128)
            power = float(np.sum(10 ** (db / 10)))
            self.assertLess(10 * np.log10(power), -150, msg=str(frequency))


if __name__ == "__main__":
    unittest.main()
