"""Synthetic robot runs with known ground truth, in the message types of the real bags."""

from dataclasses import dataclass, field

import numpy as np

from beacon_localization.bag_reader import BagData
from beacon_localization.messages import (
    AnchorArray,
    AnchorMeasurement,
    Pose2D,
    TagPose,
    WheelState,
)

ANCHORS = {
    "1419": (0.0, 0.0, 1.6),
    "0FB6": (7.233, 0.0, 1.6),
    "51B8": (-2.090, 7.228, 1.6),
    "5898": (3.760, 9.134, 1.6),
}
TAG_HEIGHT = 0.3
WHEEL_BASE = 0.325


@dataclass
class SimulationSettings:
    seed: int = 1
    period: float = 0.1  # [s] joint_states
    still: float = 3.0  # [s] standing still at the start
    speed: float = 0.3  # [m/s]
    turn_rate: float = 0.8  # [rad/s]
    side: float = 2.0  # [m] side of the square
    laps: int = 2
    start: tuple = (3.5, 2.0, 0.6)  # true global pose (x, y, theta)
    velocity_scale: tuple = (1.02, 1.0)  # systematic wheel errors (left, right)
    velocity_noise: float = 0.01  # [m/s] white noise on reported wheel speeds
    range_noise: float = 0.1  # [m]
    range_every: int = 3  # a new range set every n-th 10 Hz message
    gaps: tuple = ((10.0, 15.0),)  # [s] intervals without new ranges
    outlier_every: int = 40  # every n-th range set gets one range +2 m off
    rng: np.random.Generator = field(init=False)

    def __post_init__(self):
        self.rng = np.random.default_rng(self.seed)


def _commands(settings: SimulationSettings) -> list:
    """(linear, angular) speed per step: still, then a square driven `laps` times."""
    steps_still = round(settings.still / settings.period)
    steps_side = round(settings.side / settings.speed / settings.period)
    steps_turn = round(np.pi / 2 / settings.turn_rate / settings.period)
    lap = [(settings.speed, 0.0)] * steps_side + [(0.0, settings.turn_rate)] * steps_turn
    return [(0.0, 0.0)] * steps_still + lap * 4 * settings.laps


def _step(pose: np.ndarray, linear: float, angular: float, dt: float) -> np.ndarray:
    heading = pose[2] + 0.5 * angular * dt
    return np.array(
        [
            pose[0] + linear * dt * np.cos(heading),
            pose[1] + linear * dt * np.sin(heading),
            pose[2] + angular * dt,
        ]
    )


@dataclass
class SimulatedRun:
    bag: BagData
    truth_t: np.ndarray
    truth: np.ndarray  # (n, 3) true pose at each joint_states stamp


def simulate(settings: SimulationSettings) -> SimulatedRun:
    pose, stamp = np.array(settings.start, dtype=float), 100.0
    bag, truth_t, truth = BagData([], [], [], []), [], []
    last_ranges = None
    for index, (linear, angular) in enumerate([*_commands(settings), (0.0, 0.0)]):
        truth_t.append(stamp)
        truth.append(pose.copy())
        bag.joint_states.append(_wheel_message(stamp, linear, angular, settings))
        bag.odom.append(_robot_odometry(stamp, pose, settings))
        if index % settings.range_every == 0 and not _in_gap(stamp - 100.0, settings):
            last_ranges = _range_message(stamp, pose, index, settings)
            bag.tag_pose.append(TagPose(stamp, pose[0], pose[1], TAG_HEIGHT, 1.0, 4))
        if last_ranges is not None:  # the tag republishes the last set at 10 Hz
            bag.tag_status.append(AnchorArray(stamp, last_ranges.anchors))
        pose = _step(pose, linear, angular, settings.period)
        stamp += settings.period
    return SimulatedRun(bag, np.array(truth_t), np.array(truth))


def _in_gap(elapsed: float, settings: SimulationSettings) -> bool:
    return any(start <= elapsed < end for start, end in settings.gaps)


def _wheel_message(stamp: float, linear: float, angular: float, settings) -> WheelState:
    """Velocity in mm/s, applying from this message to the next (as in the real bags)."""
    left = (linear - angular * WHEEL_BASE / 2) * settings.velocity_scale[0]
    right = (linear + angular * WHEEL_BASE / 2) * settings.velocity_scale[1]
    moving = linear != 0.0 or angular != 0.0
    noise = settings.rng.normal(0.0, settings.velocity_noise, 2) if moving else np.zeros(2)
    return WheelState(stamp, [0.0, 0.0], [1000.0 * (left + noise[0]), 1000.0 * (right + noise[1])])


def _range_message(stamp: float, pose: np.ndarray, index: int, settings) -> AnchorArray:
    point = np.array([pose[0], pose[1], TAG_HEIGHT])
    anchors = []
    for number, (anchor_id, position) in enumerate(ANCHORS.items()):
        distance = np.linalg.norm(point - np.array(position)) + settings.rng.normal(
            0.0, settings.range_noise
        )
        if (
            number == 0
            and index % (settings.outlier_every * settings.range_every) == 0
            and index > 0
        ):
            distance += 2.0
        anchors.append(AnchorMeasurement(anchor_id, *position, float(distance), 1.0, 1.0))
    return AnchorArray(stamp, anchors)


def _robot_odometry(stamp: float, pose: np.ndarray, settings: SimulationSettings) -> Pose2D:
    """A perfect robot odometry in its own frame: the true pose relative to the start pose."""
    start = np.array(settings.start, dtype=float)
    c, s = np.cos(start[2]), np.sin(start[2])
    dx, dy = pose[0] - start[0], pose[1] - start[1]
    return Pose2D(stamp, c * dx + s * dy, -s * dx + c * dy, pose[2] - start[2])
