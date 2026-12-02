"""Online EKF localizer: feed it messages in time order (from a bag or from ROS).

Control input: joint_states.velocity. The encoder ticks between messages k-1
and k match velocity[k-1] * dt to 0.2-0.3 mm (docs/knowledge/data.md), so
each velocity is held until the next joint_states message (zero-order hold)
and the filter can predict exactly to any measurement time in between.
"""

from dataclasses import dataclass

import numpy as np

from beacon_localization.messages import WheelState

from .config import EkfConfig
from .initializer import InitialPose, PoseInitializer
from .kalman_filter import ExtendedKalmanFilter, UpdateResult
from .measurement_sources import MeasurementSource
from .motion_model import DiffDriveMotionModel, WheelStep


@dataclass(frozen=True)
class Estimate:
    stamp: float
    state: np.ndarray
    covariance: np.ndarray


@dataclass(frozen=True)
class UpdateRecord:
    stamp: float
    prior_state: np.ndarray  # state predicted to the measurement time, before the update
    result: UpdateResult


class EkfLocalizer:
    def __init__(self, config: EkfConfig, source: MeasurementSource):
        self._config = config
        self._source = source
        self._model = DiffDriveMotionModel(config.odometry.wheel_base, config.noise.wheel_noise)
        self._initializer = PoseInitializer(config.init)
        self._filter: ExtendedKalmanFilter | None = None
        self._local_pose = np.zeros(3)  # dead reckoning in the start frame, until initialized
        self._wheel_speeds: tuple | None = None  # (left, right) [m/s]
        self._stamp: float | None = None
        self.initial_pose: InitialPose | None = None

    @property
    def source(self) -> MeasurementSource:
        return self._source

    @property
    def is_initialized(self) -> bool:
        return self._filter is not None

    def estimate(self) -> Estimate | None:
        if self._filter is None:
            return None
        return Estimate(self._stamp, self._filter.state.copy(), self._filter.covariance.copy())

    def on_wheels(self, msg: WheelState) -> None:
        self._advance_to(msg.stamp)
        odometry = self._config.odometry
        self._wheel_speeds = (
            msg.velocity[odometry.left_index] * odometry.velocity_to_mps,
            msg.velocity[odometry.right_index] * odometry.velocity_to_mps,
        )

    def on_measurement(self, msg) -> UpdateRecord | None:
        """Returns the update record, or None for repeats and before initialization."""
        if not self._source.is_new(msg):
            return None
        self._advance_to(msg.stamp)
        if self._filter is None:
            self._collect_for_initialization(msg)
            return None
        observation = self._source.observation(self._filter.state, msg)
        if observation is None:
            return None
        prior = self._filter.state.copy()
        return UpdateRecord(self._stamp, prior, self._filter.update(observation, self._source.gate))

    def _advance_to(self, stamp: float) -> None:
        """Predicts with the held wheel speeds up to stamp (older stamps are not replayed)."""
        if self._stamp is None or self._wheel_speeds is None:
            self._stamp = stamp
            return
        elapsed = stamp - self._stamp
        if elapsed <= 0.0:
            return
        step = WheelStep(self._wheel_speeds[0] * elapsed, self._wheel_speeds[1] * elapsed)
        if self._filter is None:
            self._local_pose = self._model.predict(self._local_pose, step).state
        else:
            self._filter.predict(self._model.predict(self._filter.state, step))
        self._stamp = stamp

    def _collect_for_initialization(self, msg) -> None:
        position = self._source.position(msg)
        if position is None:
            return
        self._initializer.add(position, self._local_pose)
        if not self._initializer.is_ready():
            return
        self.initial_pose = self._initializer.solve(self._local_pose)
        self._filter = ExtendedKalmanFilter(self.initial_pose.state, self.initial_pose.covariance)
