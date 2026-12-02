"""Chi-square outlier gates on the normalized innovation squared (NIS)."""

from abc import ABC, abstractmethod

import numpy as np
from scipy.stats import chi2

from .observation_models import Observation


def normalized_innovation_squared(innovation: np.ndarray, covariance: np.ndarray) -> float:
    """NIS = nu^T S^-1 nu."""
    return float(innovation @ np.linalg.solve(covariance, innovation))


class Gate(ABC):
    """Decides which components of an observation are used."""

    @abstractmethod
    def accepted(self, observation: Observation, innovation_cov: np.ndarray) -> np.ndarray:
        """Boolean mask over the observation components."""


class ComponentGate(Gate):
    """Tests each component alone (ranges): nu_i^2 / S_ii <= chi2(1)."""

    def __init__(self, probability: float):
        self.threshold = float(chi2.ppf(probability, 1))

    def accepted(self, observation: Observation, innovation_cov: np.ndarray) -> np.ndarray:
        nis = observation.innovation**2 / np.diag(innovation_cov)
        return nis <= self.threshold


class JointGate(Gate):
    """Tests the whole vector (tag_pose x, y): all components kept or all rejected."""

    def __init__(self, probability: float, dimension: int):
        self.threshold = float(chi2.ppf(probability, dimension))

    def accepted(self, observation: Observation, innovation_cov: np.ndarray) -> np.ndarray:
        nis = normalized_innovation_squared(observation.innovation, innovation_cov)
        return np.full(observation.dimension, nis <= self.threshold)
