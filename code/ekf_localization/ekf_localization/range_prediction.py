"""Ground-truth-free check: how well does each method predict the next raw range set?

For every new range set at time t, each method's position is taken from its
last sample strictly before t, so no method has used the ranges it is scored
on. The score is the residual r_i - |p - a_i| over all anchors.
"""

from dataclasses import dataclass

import numpy as np

from beacon_localization.bag_reader import BagData
from beacon_localization.beacon_localizer import measurement_key
from beacon_localization.trajectories import Trajectory

from .trajectory_tools import last_before


@dataclass(frozen=True)
class RangeSet:
    stamp: float
    anchors: np.ndarray  # (n, 3)
    ranges: np.ndarray  # (n,)


@dataclass(frozen=True)
class RangePredictionStats:
    name: str
    ranges: int
    rmse: float
    median_abs: float
    p95_abs: float


def new_range_sets(bag: BagData, start: float) -> list:
    sets, last_key = [], None
    for msg in bag.tag_status:
        key = measurement_key(msg)
        valid = [a for a in msg.anchors if a.distance > 0.0]
        if key != last_key and valid and msg.stamp >= start:
            positions = np.array([a.position for a in valid])
            sets.append(RangeSet(msg.stamp, positions, np.array([a.distance for a in valid])))
        last_key = key
    return sets


def range_residuals(traj: Trajectory, sets: list, tag_height: float) -> np.ndarray:
    times = np.array([s.stamp for s in sets])
    valid, xy = last_before(traj, times)
    residuals = []
    for range_set, position, ok in zip(sets, xy, valid, strict=True):
        if not ok:
            continue
        point = np.array([position[0], position[1], tag_height])
        residuals.append(range_set.ranges - np.linalg.norm(range_set.anchors - point, axis=1))
    return np.concatenate(residuals) if residuals else np.array([])


def range_prediction_stats(name: str, residuals: np.ndarray) -> RangePredictionStats:
    if len(residuals) == 0:
        return RangePredictionStats(name, 0, *([float("nan")] * 3))
    absolute = np.abs(residuals)
    return RangePredictionStats(
        name,
        len(residuals),
        float(np.sqrt(np.mean(residuals**2))),
        float(np.median(absolute)),
        float(np.percentile(absolute, 95)),
    )
