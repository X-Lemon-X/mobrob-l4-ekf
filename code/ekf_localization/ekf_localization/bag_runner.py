"""Runs the EKF over a recorded bag and keeps everything needed for evaluation."""

from dataclasses import dataclass, field

import numpy as np

from beacon_localization.bag_reader import BagData
from beacon_localization.trajectories import Trajectory

from .config import EkfConfig, ObservationMode
from .initializer import InitialPose
from .localizer import EkfLocalizer, UpdateRecord
from .measurement_sources import make_source

WHEELS_FIRST = 0  # on equal stamps, apply the wheel speeds before the measurement
MEASUREMENT_SECOND = 1

METHOD_NAMES = {
    ObservationMode.RANGES: "EKF baseline (ranges)",
    ObservationMode.TAG_POSE: "EKF simple (tag_pose)",
}


@dataclass
class EkfRun:
    name: str
    stamps: list = field(default_factory=list)
    states: list = field(default_factory=list)
    covariances: list = field(default_factory=list)
    updates: list = field(default_factory=list)  # UpdateRecord
    initial_pose: InitialPose | None = None

    @property
    def start(self) -> float:
        return self.stamps[0]

    def trajectory(self) -> Trajectory:
        states = np.array(self.states).reshape(-1, 3)
        return Trajectory(self.name, np.array(self.stamps), states[:, :2], "global")

    def covariance_array(self) -> np.ndarray:
        return np.array(self.covariances).reshape(-1, 3, 3)


def time_ordered_events(bag: BagData, measurement_topic: str) -> list:
    """(stamp, priority, message) of wheels and the chosen measurement topic, sorted."""
    wheels = [(m.stamp, WHEELS_FIRST, i, m) for i, m in enumerate(bag.joint_states)]
    measurements = getattr(bag, measurement_topic)
    measured = [(m.stamp, MEASUREMENT_SECOND, i, m) for i, m in enumerate(measurements)]
    return [(stamp, priority, msg) for stamp, priority, _, msg in sorted(wheels + measured)]


class BagRunner:
    def __init__(self, config: EkfConfig):
        self._config = config

    def run(self, bag: BagData) -> EkfRun:
        localizer = EkfLocalizer(self._config, make_source(self._config))
        run = EkfRun(METHOD_NAMES[ObservationMode(self._config.mode)])
        for _, priority, msg in time_ordered_events(bag, localizer.source.topic):
            record = self._feed(localizer, priority, msg)
            if record is not None:
                run.updates.append(record)
            self._store_estimate(localizer, run)
        run.initial_pose = localizer.initial_pose
        return run

    @staticmethod
    def _feed(localizer: EkfLocalizer, priority: int, msg) -> UpdateRecord | None:
        if priority == WHEELS_FIRST:
            localizer.on_wheels(msg)
            return None
        return localizer.on_measurement(msg)

    @staticmethod
    def _store_estimate(localizer: EkfLocalizer, run: EkfRun) -> None:
        estimate = localizer.estimate()
        if estimate is None:
            return
        if run.stamps and estimate.stamp == run.stamps[-1]:
            run.states[-1], run.covariances[-1] = estimate.state, estimate.covariance
            return
        run.stamps.append(estimate.stamp)
        run.states.append(estimate.state)
        run.covariances.append(estimate.covariance)
