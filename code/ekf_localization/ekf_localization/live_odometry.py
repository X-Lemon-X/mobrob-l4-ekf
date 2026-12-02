"""All lab 2/3 odometries for the live view, mapped into the global frame.

Odometry has its own frame. It is aligned once, when the baseline EKF starts,
by a rigid fit to the trilateration fixes received until then ("start fit",
as in the offline comparison). The transform is then frozen, so the drift of
each odometry stays visible.
"""

import numpy as np

from beacon_localization.config import OdometryConfig
from beacon_localization.messages import Pose2D, WheelState
from beacon_localization.odometry import EncoderOdometry, VelocityOdometry
from beacon_localization.trajectories import Trajectory

from .trajectory_tools import start_transform

ROBOT_ODOM = "odom (robot)"
TICKS = "odom (ours, ticks)"
CALIBRATED = "odom (ours, ticks calibrated)"
VELOCITY = "odom (ours, velocity)"
ODOMETRY_NAMES = (ROBOT_ODOM, TICKS, CALIBRATED, VELOCITY)
MIN_SAMPLES = 2  # a rigid fit needs at least two points


class LiveOdometries:
    def __init__(self, config: OdometryConfig, max_sync_gap: float):
        self._wheel_odometries = {
            TICKS: EncoderOdometry(config),
            CALIBRATED: EncoderOdometry(config, config.tick_calibration),
            VELOCITY: VelocityOdometry(config),
        }
        self._max_gap = max_sync_gap
        self._local = {name: [] for name in ODOMETRY_NAMES}  # (t, x, y) in each odometry frame
        self._reference = []  # (t, x, y) UWB fixes used for the alignment
        self._transforms = {}  # name -> (rotation, offset)
        self.aligned_at = None

    @property
    def is_aligned(self) -> bool:
        return self.aligned_at is not None

    def on_wheels(self, msg: WheelState) -> None:
        for name, odometry in self._wheel_odometries.items():
            pose = odometry.update(msg)
            self._local[name].append((pose.stamp, pose.x, pose.y))

    def on_robot_odom(self, pose: Pose2D) -> None:
        self._local[ROBOT_ODOM].append((pose.stamp, pose.x, pose.y))

    def add_reference(self, stamp: float, x: float, y: float) -> None:
        if not self.is_aligned:
            self._reference.append((stamp, x, y))

    def align(self, end: float) -> None:
        """Fits each odometry to the reference fixes up to end; done once."""
        if self.is_aligned or len(self._reference) < MIN_SAMPLES:
            return
        reference = _trajectory("reference", self._reference)
        for name, samples in self._local.items():
            if len(samples) < MIN_SAMPLES:
                continue
            try:
                trajectory = _trajectory(name, samples)
                self._transforms[name] = start_transform(trajectory, reference, end, self._max_gap)
            except ValueError:
                continue  # this odometry has no data around the fixes; it is not drawn
        self.aligned_at = end

    def paths(self) -> dict:
        """name -> [(x, y)] in the global frame; only aligned odometries."""
        return {name: [tuple(p) for p in self._global_xy(name)] for name in self._transforms}

    def latest(self, name: str):
        """Last global position of an aligned odometry, or None."""
        if name not in self._transforms or not self._local[name]:
            return None
        _, x, y = self._local[name][-1]
        rotation, offset = self._transforms[name]
        return tuple(rotation @ np.array([x, y]) + offset)

    def _global_xy(self, name: str) -> np.ndarray:
        rotation, offset = self._transforms[name]
        local = np.array(self._local[name])[:, 1:]
        return local @ rotation.T + offset


def _trajectory(name: str, samples: list) -> Trajectory:
    data = np.array(samples, dtype=float)
    return Trajectory(name, data[:, 0], data[:, 1:], "odom")
