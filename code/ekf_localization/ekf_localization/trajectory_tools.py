"""Small operations on lab 3 Trajectory objects."""

import numpy as np

from beacon_localization.evaluation import rigid_transform_2d, sample_at
from beacon_localization.trajectories import Trajectory

MIN_MATCHED = 2  # a rigid 2D fit needs at least two point pairs


def window(traj: Trajectory, start: float) -> Trajectory:
    """Samples at or after start."""
    keep = traj.t >= start
    return Trajectory(traj.name, traj.t[keep], traj.xy[keep], traj.frame)


def renamed(traj: Trajectory, name: str, frame: str) -> Trajectory:
    return Trajectory(name, traj.t, traj.xy, frame)


def align_on_start(
    traj: Trajectory, reference: Trajectory, end: float, max_gap: float
) -> Trajectory:
    """Rigid transform fitted only on reference samples before end, applied to the whole run.

    This is what an online method knows at time end, unlike the whole-run fit of lab 3.
    """
    rotation, offset = start_transform(traj, reference, end, max_gap)
    return Trajectory(traj.name, traj.t, traj.xy @ rotation.T + offset, "global (start fit)")


def start_transform(traj: Trajectory, reference: Trajectory, end: float, max_gap: float):
    """(rotation, offset) mapping traj onto the reference samples before end.

    Raises ValueError when fewer than two samples can be matched in time.
    """
    early = window_until(reference, end)
    mask, xy = sample_at(traj, early.t, max_gap)
    if mask.sum() < MIN_MATCHED:
        raise ValueError(f"{traj.name}: only {mask.sum()} samples match the reference in time")
    return rigid_transform_2d(xy[mask], early.xy[mask])


def window_until(traj: Trajectory, end: float) -> Trajectory:
    keep = traj.t <= end
    return Trajectory(traj.name, traj.t[keep], traj.xy[keep], traj.frame)


def resample(traj: Trajectory, times: np.ndarray, max_gap: float) -> Trajectory:
    """traj at the given times (interpolated as in lab 3); times it cannot cover are dropped."""
    valid, xy = sample_at(traj, times, max_gap)
    return Trajectory(traj.name, times[valid], xy[valid], traj.frame)


def last_before(traj: Trajectory, times: np.ndarray):
    """Position of the last sample strictly before each time. Returns (valid_mask, xy)."""
    index = np.searchsorted(traj.t, times, side="left") - 1
    valid = index >= 0
    return valid, traj.xy[np.clip(index, 0, len(traj.t) - 1)]
