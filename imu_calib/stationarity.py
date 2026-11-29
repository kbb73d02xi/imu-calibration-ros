"""Sliding-window stillness check for the calibration recorder.

A whole-window standard deviation check after the fact rejects a bad capture
only when it is already finished. This gate looks at the last few dozen
samples, so a hand bump or a motor twitch restarts the capture immediately.
"""
from __future__ import annotations

import math
from collections import deque
from typing import Deque

from imu_calib.calibrator import ImuSample

DEFAULT_WINDOW = 50
ACCEL_LIMIT = 0.25  # m/s^2
GYRO_LIMIT = 0.05  # rad/s


class StationarityGate:
    """Track whether the most recent samples are within noise limits."""

    def __init__(
        self,
        window: int = DEFAULT_WINDOW,
        accel_limit: float = ACCEL_LIMIT,
        gyro_limit: float = GYRO_LIMIT,
    ) -> None:
        if window < 2:
            raise ValueError("window must hold at least two samples")
        self._window = window
        self._accel_limit = accel_limit
        self._gyro_limit = gyro_limit
        self._history: Deque[ImuSample] = deque(maxlen=window)

    @property
    def ready(self) -> bool:
        return len(self._history) == self._window

    def reset(self) -> None:
        self._history.clear()

    def _std(self, names: tuple[str, ...]) -> list[float]:
        result = []
        for name in names:
            values = [getattr(sample, name) for sample in self._history]
            mean = sum(values) / len(values)
            result.append(math.sqrt(sum((v - mean) ** 2 for v in values) / len(values)))
        return result

    def update(self, sample: ImuSample) -> bool:
        """Feed one sample; True only when the window is full and quiet."""
        self._history.append(sample)
        if not self.ready:
            return False
        return (
            max(self._std(("ax", "ay", "az"))) <= self._accel_limit
            and max(self._std(("gx", "gy", "gz"))) <= self._gyro_limit
        )
