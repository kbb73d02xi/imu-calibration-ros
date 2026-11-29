"""Bias and gravity-scale estimation for a static IMU window.

The estimator assumes the sensor rests still, so the mean reading is pure
bias plus the gravity vector. Scale is derived from the mean vector norm.
Nothing here imports rclpy, so the math is testable on its own.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, Sequence

GRAVITY = 9.80665
MIN_SAMPLES = 200
MAX_ACCEL_STD = 0.5  # m/s^2
MAX_GYRO_STD = 0.1  # rad/s
MAX_GRAVITY_ERROR = 0.15  # fraction of gravity


class CalibrationError(ValueError):
    """The sample window is too short, too noisy or not gravity aligned."""


@dataclass(frozen=True)
class ImuSample:
    ax: float
    ay: float
    az: float
    gx: float
    gy: float
    gz: float


@dataclass(frozen=True)
class Calibration:
    accel_bias: tuple[float, float, float]
    gyro_bias: tuple[float, float, float]
    accel_scale: tuple[float, float, float]
    sample_count: int

    def to_dict(self) -> dict:
        return {
            "accel_bias": list(self.accel_bias),
            "gyro_bias": list(self.gyro_bias),
            "accel_scale": list(self.accel_scale),
            "sample_count": self.sample_count,
        }


def _mean_std(values: Sequence[float]) -> tuple[float, float]:
    n = len(values)
    mean = sum(values) / n
    variance = sum((v - mean) ** 2 for v in values) / max(n - 1, 1)
    return mean, math.sqrt(variance)


def estimate(samples: Iterable[ImuSample], gravity: float = GRAVITY) -> Calibration:
    """Return bias and scale for a static window, or raise CalibrationError."""
    rows = list(samples)
    if len(rows) < MIN_SAMPLES:
        raise CalibrationError(f"need at least {MIN_SAMPLES} samples, got {len(rows)}")

    accel_mean = []
    gyro_mean = []
    for axis in ("ax", "ay", "az"):
        mean, std = _mean_std([getattr(row, axis) for row in rows])
        if std > MAX_ACCEL_STD:
            raise CalibrationError(f"{axis} std {std:.3f} m/s^2 exceeds {MAX_ACCEL_STD}")
        accel_mean.append(mean)
    for axis in ("gx", "gy", "gz"):
        mean, std = _mean_std([getattr(row, axis) for row in rows])
        if std > MAX_GYRO_STD:
            raise CalibrationError(f"{axis} std {std:.3f} rad/s exceeds {MAX_GYRO_STD}")
        gyro_mean.append(mean)

    norm = math.sqrt(sum(value * value for value in accel_mean))
    if abs(norm - gravity) > MAX_GRAVITY_ERROR * gravity:
        raise CalibrationError(
            f"accel norm {norm:.3f} m/s^2 is not within 15% of gravity; check mounting"
        )

    scale = gravity / norm
    return Calibration(
        accel_bias=tuple(accel_mean),
        gyro_bias=tuple(gyro_mean),
        accel_scale=(scale, scale, scale),
        sample_count=len(rows),
    )


def correct(calibration: Calibration, sample: ImuSample) -> ImuSample:
    """Apply bias removal and scale to one sample.

    Because the accelerometer bias is the full static mean, the result is
    gravity compensated: a resting sensor reads zero on every axis.
    """
    return ImuSample(
        ax=(sample.ax - calibration.accel_bias[0]) * calibration.accel_scale[0],
        ay=(sample.ay - calibration.accel_bias[1]) * calibration.accel_scale[1],
        az=(sample.az - calibration.accel_bias[2]) * calibration.accel_scale[2],
        gx=sample.gx - calibration.gyro_bias[0],
        gy=sample.gy - calibration.gyro_bias[1],
        gz=sample.gz - calibration.gyro_bias[2],
    )
