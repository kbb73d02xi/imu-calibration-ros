import random
import unittest

from imu_calib.calibrator import ImuSample
from imu_calib.stationarity import StationarityGate


def sample(accel_z=9.8, noise=0.005, seed=1):
    rng = random.Random(seed)
    return ImuSample(
        ax=rng.gauss(0.0, noise),
        ay=rng.gauss(0.0, noise),
        az=accel_z + rng.gauss(0.0, noise),
        gx=rng.gauss(0.0, noise),
        gy=rng.gauss(0.0, noise),
        gz=rng.gauss(0.0, noise),
    )


class StationarityGateTest(unittest.TestCase):
    def test_needs_a_full_window(self):
        gate = StationarityGate(window=10)
        for _ in range(9):
            self.assertFalse(gate.update(sample()))
        self.assertFalse(gate.ready)
        self.assertTrue(gate.update(sample()))

    def test_quiet_window_turns_ready(self):
        gate = StationarityGate(window=10)
        results = [gate.update(sample(seed=i)) for i in range(20)]
        self.assertTrue(all(results[9:]))
        self.assertTrue(gate.ready)

    def test_bump_breaks_the_window(self):
        gate = StationarityGate(window=10, accel_limit=0.1)
        for i in range(10):
            gate.update(sample(seed=i))
        gate.update(sample(accel_z=10.9, seed=99))
        self.assertFalse(gate.update(sample(seed=100)))
        gate.reset()
        self.assertFalse(gate.ready)

    def test_short_window_is_rejected(self):
        with self.assertRaises(ValueError):
            StationarityGate(window=1)


if __name__ == "__main__":
    unittest.main()
