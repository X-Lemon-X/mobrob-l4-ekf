"""Differential-drive motion model with Jacobians (prep/README.md section 2)."""

from dataclasses import dataclass

import numpy as np

from beacon_localization.odometry import wrap_angle


@dataclass(frozen=True)
class WheelStep:
    """Distances travelled by the wheels during one prediction step [m]."""

    left: float
    right: float


@dataclass(frozen=True)
class MotionPrediction:
    state: np.ndarray  # f(x, u)
    state_jacobian: np.ndarray  # F = df/dx (3x3)
    noise_jacobian: np.ndarray  # V = df/du (3x2)
    wheel_covariance: np.ndarray  # M (2x2)

    @property
    def process_noise(self) -> np.ndarray:
        """Q = V M V^T."""
        return self.noise_jacobian @ self.wheel_covariance @ self.noise_jacobian.T


class DiffDriveMotionModel:
    """Midpoint integration: the robot moves ds along the heading halfway through the turn."""

    def __init__(self, wheel_base: float, wheel_noise: float):
        self._wheel_base = wheel_base
        self._wheel_noise = wheel_noise

    def predict(self, state: np.ndarray, step: WheelStep) -> MotionPrediction:
        distance = 0.5 * (step.left + step.right)
        rotation = (step.right - step.left) / self._wheel_base
        heading = state[2] + 0.5 * rotation
        new_state = np.array(
            [
                state[0] + distance * np.cos(heading),
                state[1] + distance * np.sin(heading),
                wrap_angle(state[2] + rotation),
            ]
        )
        return MotionPrediction(
            new_state,
            self._state_jacobian(distance, heading),
            self._noise_jacobian(distance, heading),
            self._wheel_covariance(step),
        )

    @staticmethod
    def _state_jacobian(distance: float, heading: float) -> np.ndarray:
        return np.array(
            [
                [1.0, 0.0, -distance * np.sin(heading)],
                [0.0, 1.0, distance * np.cos(heading)],
                [0.0, 0.0, 1.0],
            ]
        )

    def _noise_jacobian(self, distance: float, heading: float) -> np.ndarray:
        cos_h, sin_h = np.cos(heading), np.sin(heading)
        lever = distance / (2.0 * self._wheel_base)
        return np.array(
            [
                [0.5 * cos_h + lever * sin_h, 0.5 * cos_h - lever * sin_h],
                [0.5 * sin_h - lever * cos_h, 0.5 * sin_h + lever * cos_h],
                [-1.0 / self._wheel_base, 1.0 / self._wheel_base],
            ]
        )

    def _wheel_covariance(self, step: WheelStep) -> np.ndarray:
        variance = self._wheel_noise**2
        return np.diag([variance * abs(step.left), variance * abs(step.right)])
