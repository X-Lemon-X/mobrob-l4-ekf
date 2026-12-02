"""Extended Kalman filter: prediction and gated correction (prep/README.md section 5)."""

from dataclasses import dataclass

import numpy as np

from beacon_localization.odometry import wrap_angle

from .gating import Gate, normalized_innovation_squared
from .motion_model import MotionPrediction
from .observation_models import Observation


@dataclass(frozen=True)
class UpdateResult:
    nis: float  # NIS of all components, before gating
    dimension: int  # number of components before gating
    accepted_nis: float  # NIS of the accepted components only (0 if none)
    accepted: int
    rejected_labels: tuple


class ExtendedKalmanFilter:
    """Holds the state [x, y, theta] and its covariance."""

    def __init__(self, state: np.ndarray, covariance: np.ndarray):
        self.state = np.asarray(state, dtype=float).copy()
        self.covariance = np.asarray(covariance, dtype=float).copy()

    def predict(self, prediction: MotionPrediction) -> None:
        jacobian = prediction.state_jacobian
        self.state = prediction.state.copy()
        self.covariance = jacobian @ self.covariance @ jacobian.T + prediction.process_noise

    def update(self, observation: Observation, gate: Gate) -> UpdateResult:
        innovation_cov = self._innovation_covariance(observation)
        nis = normalized_innovation_squared(observation.innovation, innovation_cov)
        keep = gate.accepted(observation, innovation_cov)
        labels = zip(observation.labels, keep, strict=True)
        rejected = tuple(label for label, kept in labels if not kept)
        accepted_nis = 0.0
        if keep.any():
            used = observation.subset(keep)
            accepted_nis = normalized_innovation_squared(
                used.innovation, innovation_cov[np.ix_(keep, keep)]
            )
            self._correct(used)
        return UpdateResult(nis, observation.dimension, accepted_nis, int(keep.sum()), rejected)

    def _innovation_covariance(self, observation: Observation) -> np.ndarray:
        jacobian = observation.jacobian
        return jacobian @ self.covariance @ jacobian.T + observation.covariance

    def _correct(self, observation: Observation) -> None:
        jacobian = observation.jacobian
        innovation_cov = self._innovation_covariance(observation)
        gain = np.linalg.solve(innovation_cov, jacobian @ self.covariance).T
        self.state = self.state + gain @ observation.innovation
        self.state[2] = wrap_angle(self.state[2])
        # Joseph form: stays symmetric and positive definite despite rounding.
        reduction = np.eye(len(self.state)) - gain @ jacobian
        self.covariance = (
            reduction @ self.covariance @ reduction.T + gain @ observation.covariance @ gain.T
        )
