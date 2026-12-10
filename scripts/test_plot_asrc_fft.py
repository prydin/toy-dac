import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from plot_asrc_fft import load_capture, main, spectrum


class PlotAsrcFftTests(unittest.TestCase):
    def test_fft_amplitude_and_frequency(self):
        sample_rate = 4096.0
        t = np.arange(4096) / sample_rate
        frequency, dbfs = spectrum(0.5 * np.sin(2 * np.pi * 1000 * t), sample_rate)
        peak = int(np.argmax(dbfs))
        self.assertEqual(frequency[peak], 1000.0)
        self.assertAlmostEqual(dbfs[peak], 20 * np.log10(0.5), places=10)

    def test_dc_and_nyquist_scaling(self):
        samples = 0.25 + 0.5 * (-1.0) ** np.arange(64)
        _, dbfs = spectrum(samples, 64.0)
        self.assertAlmostEqual(dbfs[-1], 20 * np.log10(0.5), places=10)
        self.assertLess(dbfs[0], -200)

    def test_load_and_reject_missing_samples(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "audio.csv"
            path.write_text(
                "index,output_time_ps,data_out\n"
                "0,0,0\n1,1000,1073741824\n2,2000,-1073741824\n3,3000,0\n",
                encoding="ascii",
            )
            samples, sample_rate = load_capture(path)
            np.testing.assert_array_equal(samples, [0, 0.5, -0.5, 0])
            self.assertEqual(sample_rate, 1e9)
            path.write_text(
                "index,output_time_ps,data_out\n"
                "0,0,0\n1,1000,0\n3,3000,0\n4,4000,0\n",
                encoding="ascii",
            )
            with self.assertRaisesRegex(ValueError, "indices"):
                load_capture(path)

    def test_frequency_axes_are_logarithmic(self):
        samples = np.sin(np.arange(128))
        scales = []
        limits = []

        def capture_axes():
            for ax in plt.gcf().axes:
                scales.append(ax.get_xscale())
                limits.append(ax.get_xlim())

        with patch("plot_asrc_fft.load_capture", return_value=(samples, 44100.0)), \
                patch("sys.argv", ["plot_asrc_fft.py", "matched.csv", "offset.csv"]), \
                patch("plot_asrc_fft.plt.show", side_effect=capture_axes) as show:
            main()
            show.assert_called_once()
        self.assertEqual(scales, ["log", "log"])
        self.assertEqual(limits, [(20.0, 20000.0), (950.0, 1050.0)])

    def test_frequency_limits_must_be_positive(self):
        with patch("sys.argv", ["plot_asrc_fft.py", "a.csv", "b.csv", "--zoom", "0", "100"]):
            with self.assertRaises(SystemExit):
                main()


if __name__ == "__main__":
    unittest.main()
