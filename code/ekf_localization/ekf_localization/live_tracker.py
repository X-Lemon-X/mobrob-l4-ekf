"""Everything the live view draws, computed from decoded messages (no ROS, no matplotlib).

Runs both EKF variants, the lab 3 trilateration and all lab 2/3 odometries
side by side, so the live view needs no other node.
"""

import copy
from dataclasses import dataclass, field

import numpy as np

from beacon_localization.beacon_localizer import BeaconLocalizer
from beacon_localization.messages import AnchorArray, Pose2D, TagPose, WheelState

from .bag_runner import METHOD_NAMES
from .config import EkfConfig, ObservationMode
from .live_odometry import ODOMETRY_NAMES, LiveOdometries
from .localizer import EkfLocalizer, UpdateRecord
from .measurement_sources import make_source

TAG_POSE = "tag_pose (built-in)"
BEACON = "beacon LS (lab 3)"
BASELINE = METHOD_NAMES[ObservationMode.RANGES]
SIMPLE = METHOD_NAMES[ObservationMode.TAG_POSE]


@dataclass
class FilterView:
    """Current estimate of one EKF, for the ellipse and heading arrow."""

    state: np.ndarray
    covariance: np.ndarray


@dataclass
class LiveData:
    anchors: dict = field(default_factory=dict)  # id -> (x, y)
    paths: dict = field(default_factory=dict)  # method -> [(x, y)]
    errors: dict = field(default_factory=dict)  # method -> [(t, distance to tag_pose)]
    sigmas: dict = field(default_factory=dict)  # EKF -> [(t, sigma_xy, sigma_theta)]
    filters: dict = field(default_factory=dict)  # EKF -> FilterView
    status: str = "waiting for data (the EKFs start after ~1 m of driving)..."


class LiveTracker:
    def __init__(self, ekf_config: EkfConfig, max_sync_gap: float):
        self._filters = {}
        for mode in (ObservationMode.RANGES, ObservationMode.TAG_POSE):
            config = copy.deepcopy(ekf_config)
            config.mode = mode
            self._filters[METHOD_NAMES[mode]] = EkfLocalizer(config, make_source(config))
        self._beacon = BeaconLocalizer(ekf_config.localization)
        self._odometries = LiveOdometries(ekf_config.odometry, max_sync_gap)
        self._last_update: dict = {}
        self._first_stamp = None
        self.data = LiveData()
        self.data.paths = {name: [] for name in (TAG_POSE, BEACON, *self._filters)}
        self.data.errors = {name: [] for name in (BEACON, *ODOMETRY_NAMES, *self._filters)}
        self.data.sigmas = {name: [] for name in self._filters}

    def on_wheels(self, msg: WheelState) -> None:
        self._start_clock(msg.stamp)
        self._odometries.on_wheels(msg)
        for localizer in self._filters.values():
            localizer.on_wheels(msg)
        self._record_filters()

    def on_odom(self, pose: Pose2D) -> None:
        self._start_clock(pose.stamp)
        self._odometries.on_robot_odom(pose)

    def on_status(self, msg: AnchorArray) -> None:
        self._start_clock(msg.stamp)
        for anchor in msg.anchors:
            self.data.anchors[anchor.anchor_id] = (anchor.x, anchor.y)
        fix = self._beacon.process(msg)
        if fix is not None:
            self.data.paths[BEACON].append((fix.x, fix.y))
            self._odometries.add_reference(fix.stamp, fix.x, fix.y)
        self._measure(BASELINE, msg)

    def on_tag(self, msg: TagPose) -> None:
        self._start_clock(msg.stamp)
        path = self.data.paths[TAG_POSE]
        if path and path[-1] == (msg.x, msg.y):
            return
        path.append((msg.x, msg.y))
        self._measure(SIMPLE, msg)
        self._record_errors(msg)

    def snapshot(self) -> LiveData:
        data = copy.deepcopy(self.data)
        data.paths.update(self._odometries.paths())
        return data

    def _start_clock(self, stamp: float) -> None:
        if self._first_stamp is None:
            self._first_stamp = stamp

    def _measure(self, name: str, msg) -> None:
        record = self._filters[name].on_measurement(msg)
        if record is not None:
            self._last_update[name] = record
        self._record_filters()

    def _record_filters(self) -> None:
        for name, localizer in self._filters.items():
            estimate = localizer.estimate()
            if estimate is None:
                continue
            if name == BASELINE:
                self._odometries.align(estimate.stamp)  # once, when the baseline EKF starts
            self.data.paths[name].append((estimate.state[0], estimate.state[1]))
            self.data.filters[name] = FilterView(estimate.state, estimate.covariance)
            sigma = np.sqrt(np.diag(estimate.covariance))
            elapsed = estimate.stamp - self._first_stamp
            self.data.sigmas[name].append(
                (elapsed, float(np.hypot(sigma[0], sigma[1])), float(sigma[2]))
            )
        self.data.status = self._status()

    def _record_errors(self, tag: TagPose) -> None:
        elapsed = tag.stamp - self._first_stamp
        for name in self.data.errors:
            position = self._latest_position(name)
            if position is not None:
                distance = float(np.hypot(position[0] - tag.x, position[1] - tag.y))
                self.data.errors[name].append((elapsed, distance))

    def _latest_position(self, name: str):
        if name in ODOMETRY_NAMES:
            return self._odometries.latest(name)
        path = self.data.paths[name]
        return path[-1] if path else None

    def _status(self) -> str:
        view = self.data.filters.get(BASELINE)
        if view is None:
            return self.data.status
        x, y, theta = view.state
        sigma = np.sqrt(np.diag(view.covariance))
        text = (
            f"baseline EKF x={x:6.2f} y={y:6.2f} θ={np.degrees(theta):7.1f}° "
            f"σxy={np.hypot(sigma[0], sigma[1]):.3f} m σθ={np.degrees(sigma[2]):.1f}°"
        )
        record: UpdateRecord = self._last_update.get(BASELINE)
        if record is not None:
            result = record.result
            text += f" | last update {result.accepted}/{result.dimension} ranges, "
            text += f"NIS/dim={result.nis / result.dimension:.2f}"
        return text
