"""Observation models with Jacobians (prep/README.md sections 3 and 4)."""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Observation:
    """A linearized measurement: z = h(x) + v, v ~ N(0, R)."""

    measured: np.ndarray  # z (n,)
    predicted: np.ndarray  # h(x) (n,)
    jacobian: np.ndarray  # H (n, 3)
    covariance: np.ndarray  # R (n, n)
    labels: tuple  # one name per component, for logs

    @property
    def innovation(self) -> np.ndarray:
        return self.measured - self.predicted

    @property
    def dimension(self) -> int:
        return len(self.measured)

    def subset(self, keep: np.ndarray) -> "Observation":
        """Only the components where keep is True."""
        return Observation(
            self.measured[keep],
            self.predicted[keep],
            self.jacobian[keep],
            self.covariance[np.ix_(keep, keep)],
            tuple(label for label, kept in zip(self.labels, keep, strict=True) if kept),
        )


class RangeModel:
    """Baseline: distance from the tag (fixed height) to each anchor."""

    def __init__(self, tag_height: float, sigma: float):
        self._tag_height = tag_height
        self._sigma = sigma

    def observe(self, state: np.ndarray, anchors: np.ndarray, ranges: np.ndarray, labels: tuple):
        """anchors: (n, 3) positions [m], ranges: (n,) measured distances [m]."""
        delta = np.column_stack(
            [state[0] - anchors[:, 0], state[1] - anchors[:, 1], self._tag_height - anchors[:, 2]]
        )
        predicted = np.linalg.norm(delta, axis=1)
        jacobian = np.column_stack([delta[:, :2] / predicted[:, None], np.zeros(len(ranges))])
        covariance = self._sigma**2 * np.eye(len(ranges))
        return Observation(np.asarray(ranges, dtype=float), predicted, jacobian, covariance, labels)


class PositionModel:
    """Simple: the tag reports (x, y) directly, so H selects the position."""

    JACOBIAN = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
    LABELS = ("x", "y")

    def __init__(self, sigma: float):
        self._sigma = sigma

    def observe(self, state: np.ndarray, position: np.ndarray) -> Observation:
        return Observation(
            np.asarray(position, dtype=float),
            state[:2].copy(),
            self.JACOBIAN,
            self._sigma**2 * np.eye(2),
            self.LABELS,
        )
