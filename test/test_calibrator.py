import random
import unittest

from imu_calib.calibrator import CalibrationError, ImuSample, correct, estimate


def static_window(
    accel=(0.2, -0.1, 9.5),
    gyro=(0.01, -0.02, 0.005),
    count=500,
    noise=0.01,
    seed=7,
):
    rng = random.Random(seed)
    return [
        ImuSample(
            ax=accel[0] + rng.gauss(0.0, noise),
            ay=accel[1] + rng.gauss(0.0, noise),
            az=accel[2] + rng.gauss(0.0, noise),
            gx=gyro[0] + rng.gauss(0.0, noise),
            gy=gyro[1] + rng.gauss(0.0, noise),
            gz=gyro[2] + rng.gauss(0.0, noise),
        )
        for _ in range(count)
    ]


class EstimateTest(unittest.TestCase):
    def test_recovers_bias_and_scale(self):
        calibration = estimate(static_window())
        for got, want in zip(calibration.accel_bias, (0.2, -0.1, 9.5)):
            self.assertAlmostEqual(got, want, delta=0.01)
        for got, want in zip(calibration.gyro_bias, (0.01, -0.02, 0.005)):
            self.assertAlmostEqual(got, want, delta=0.01)
        self.assertEqual(calibration.sample_count, 500)

    def test_corrected_sample_is_zero_at_rest(self):
        calibration = estimate(static_window())
        fixed = correct(calibration, ImuSample(0.2, -0.1, 9.5, 0.01, -0.02, 0.005))
        self.assertAlmostEqual(fixed.ax, 0.0, delta=0.02)
        self.assertAlmostEqual(fixed.ay, 0.0, delta=0.02)
        self.assertAlmostEqual(fixed.az, 0.0, delta=0.02)
        self.assertAlmostEqual(fixed.gx, 0.0, delta=0.02)
        self.assertAlmostEqual(fixed.gy, 0.0, delta=0.02)
        self.assertAlmostEqual(fixed.gz, 0.0, delta=0.02)

    def test_short_window_is_rejected(self):
        with self.assertRaises(CalibrationError):
            estimate(static_window(count=50))

    def test_noisy_window_is_rejected(self):
        with self.assertRaises(CalibrationError):
            estimate(static_window(noise=1.0))

    def test_wrong_gravity_norm_is_rejected(self):
        with self.assertRaises(CalibrationError):
            estimate(static_window(accel=(0.0, 0.0, 4.0)))


if __name__ == "__main__":
    unittest.main()
