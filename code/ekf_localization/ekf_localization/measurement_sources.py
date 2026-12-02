"""One strategy per T1 variant: which topic corrects the filter and how.

Both topics are republished at 10 Hz with unchanged content between real
measurements, so each source skips repeats (docs/knowledge/data.md).
"""

from abc import ABC, abstractmethod

import numpy as np

from beacon_localization.beacon_localizer import measurement_key
from beacon_localization.messages import AnchorArray, TagPose
from beacon_localization.trilateration import Trilaterator

from .config import EkfConfig, ObservationMode
from .gating import ComponentGate, Gate, JointGate
from .observation_models import Observation, PositionModel, RangeModel


class MeasurementSource(ABC):
    topic: str  # topic suffix, e.g. "tag_status"
    gate: Gate

    def __init__(self):
        self._last_key = None

    def is_new(self, msg) -> bool:
        key = self._key(msg)
        is_new = key != self._last_key
        self._last_key = key
        return is_new

    @abstractmethod
    def _key(self, msg) -> tuple:
        """Content that identifies one real measurement."""

    @abstractmethod
    def position(self, msg) -> np.ndarray | None:
        """Global (x, y) from this message alone, used to initialize the filter."""

    @abstractmethod
    def observation(self, state: np.ndarray, msg) -> Observation | None:
        """Linearized observation at the given state, or None if unusable."""


class RangeSource(MeasurementSource):
    """Baseline (variant 2): every anchor range is one observation component."""

    topic = "tag_status"

    def __init__(self, config: EkfConfig):
        super().__init__()
        self._model = RangeModel(config.localization.tag_height, config.noise.range_sigma)
        self._trilaterator = Trilaterator(config.localization)
        self.gate = ComponentGate(config.gate.probability)

    def _key(self, msg: AnchorArray) -> tuple:
        return measurement_key(msg)

    @staticmethod
    def _valid(msg: AnchorArray):
        anchors = [a for a in msg.anchors if a.distance > 0.0]
        positions = np.array([a.position for a in anchors]).reshape(-1, 3)
        ranges = np.array([a.distance for a in anchors])
        return positions, ranges, tuple(a.anchor_id for a in anchors)

    def position(self, msg: AnchorArray) -> np.ndarray | None:
        positions, ranges, _ = self._valid(msg)
        fix = self._trilaterator.solve(msg.stamp, positions, ranges)
        return None if fix is None else np.array([fix.x, fix.y])

    def observation(self, state: np.ndarray, msg: AnchorArray) -> Observation | None:
        positions, ranges, labels = self._valid(msg)
        if len(ranges) == 0:
            return None
        return self._model.observe(state, positions, ranges, labels)


class TagPoseSource(MeasurementSource):
    """Simple (variant 1): the built-in position is a direct (x, y) observation."""

    topic = "tag_pose"

    def __init__(self, config: EkfConfig):
        super().__init__()
        self._model = PositionModel(config.noise.position_sigma)
        self.gate = JointGate(config.gate.probability, len(PositionModel.LABELS))

    def _key(self, msg: TagPose) -> tuple:
        return (msg.x, msg.y, msg.z)

    def position(self, msg: TagPose) -> np.ndarray | None:
        return np.array([msg.x, msg.y])

    def observation(self, state: np.ndarray, msg: TagPose) -> Observation | None:
        return self._model.observe(state, np.array([msg.x, msg.y]))


SOURCES = {
    ObservationMode.RANGES: RangeSource,
    ObservationMode.TAG_POSE: TagPoseSource,
}


def make_source(config: EkfConfig) -> MeasurementSource:
    return SOURCES[ObservationMode(config.mode)](config)
