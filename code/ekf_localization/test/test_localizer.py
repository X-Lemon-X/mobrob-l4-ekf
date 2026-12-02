"""Localizer behaviour: repeats, timing, and a full simulated run with ground truth."""

import numpy as np
import pytest
from sim_helpers import TAG_HEIGHT, SimulationSettings, simulate

from beacon_localization.beacon_localizer import BeaconLocalizer
from beacon_localization.config import LocalizationConfig, OdometryConfig
from beacon_localization.messages import AnchorArray, AnchorMeasurement, TagPose, WheelState
from beacon_localization.odometry import VelocityOdometry
from beacon_localization.trajectories import Trajectory
from ekf_localization.bag_runner import BagRunner, time_ordered_events
from ekf_localization.config import EkfConfig, ObservationMode
from ekf_localization.localizer import EkfLocalizer
from ekf_localization.measurement_sources import RangeSource, TagPoseSource, make_source
from ekf_localization.trajectory_tools import align_on_start


def anchor_array(stamp: float, distances: list) -> AnchorArray:
    ids = ("1419", "0FB6", "51B8")
    positions = ((0.0, 0.0, 1.6), (7.233, 0.0, 1.6), (-2.09, 7.228, 1.6))
    anchors = [
        AnchorMeasurement(i, *p, d, 1.0, 1.0)
        for i, p, d in zip(ids, positions, distances, strict=True)
    ]
    return AnchorArray(stamp, anchors)


def test_repeated_range_sets_are_skipped():
    source = RangeSource(EkfConfig())
    assert source.is_new(anchor_array(1.0, [2.0, 5.0, 7.0]))
    assert not source.is_new(anchor_array(1.1, [2.0, 5.0, 7.0]))  # same content, new stamp
    assert source.is_new(anchor_array(1.2, [2.1, 5.0, 7.0]))


def test_repeated_tag_pose_is_skipped():
    source = TagPoseSource(EkfConfig(mode=ObservationMode.TAG_POSE))
    assert source.is_new(TagPose(1.0, 2.0, 3.0, 0.3, 1.0, 4))
    assert not source.is_new(TagPose(1.1, 2.0, 3.0, 0.3, 1.0, 4))


def test_invalid_ranges_are_dropped():
    source = RangeSource(EkfConfig())
    obs = source.observation(np.array([3.0, 3.0, 0.0]), anchor_array(1.0, [2.0, 0.0, 7.0]))
    assert obs.labels == ("1419", "51B8")


def test_make_source_follows_mode():
    assert isinstance(make_source(EkfConfig(mode=ObservationMode.RANGES)), RangeSource)
    assert isinstance(make_source(EkfConfig(mode=ObservationMode.TAG_POSE)), TagPoseSource)


def test_wheels_come_before_measurements_with_equal_stamps():
    run = simulate(SimulationSettings(laps=1))
    events = time_ordered_events(run.bag, "tag_status")
    stamps = [e[0] for e in events]
    assert stamps == sorted(stamps)
    first_measurement = next(i for i, e in enumerate(events) if e[1] == 1)
    assert events[first_measurement - 1][0] == events[first_measurement][0]


def test_wheel_speed_is_held_until_the_next_message():
    """velocity[k] applies from message k to k+1, so a measurement in between sees half a step."""
    localizer = EkfLocalizer(EkfConfig(), make_source(EkfConfig()))
    localizer.on_wheels(WheelState(0.0, [0, 0], [500.0, 500.0]))  # 0.5 m/s straight
    localizer._advance_to(0.05)
    np.testing.assert_allclose(localizer._local_pose, [0.025, 0.0, 0.0])
    localizer.on_wheels(WheelState(0.1, [0, 0], [0.0, 0.0]))
    np.testing.assert_allclose(localizer._local_pose, [0.05, 0.0, 0.0])
    localizer._advance_to(0.5)  # stopped: no further motion
    np.testing.assert_allclose(localizer._local_pose, [0.05, 0.0, 0.0])


def errors_to_truth(trajectory: Trajectory, truth_t: np.ndarray, truth: np.ndarray) -> np.ndarray:
    keep = truth_t >= trajectory.t[0]
    x = np.interp(truth_t[keep], trajectory.t, trajectory.xy[:, 0])
    y = np.interp(truth_t[keep], trajectory.t, trajectory.xy[:, 1])
    return np.hypot(x - truth[keep, 0], y - truth[keep, 1])


def beacon_trajectory(bag) -> Trajectory:
    localizer = BeaconLocalizer(LocalizationConfig(tag_height=TAG_HEIGHT))
    fixes = [f for f in (localizer.process(m) for m in bag.tag_status) if f is not None]
    return Trajectory(
        "LS", np.array([f.stamp for f in fixes]), np.array([[f.x, f.y] for f in fixes]), "global"
    )


def odometry_trajectory(bag) -> Trajectory:
    odometry = VelocityOdometry(OdometryConfig())
    poses = [odometry.update(m) for m in bag.joint_states]
    return Trajectory(
        "odom", np.array([p.stamp for p in poses]), np.array([[p.x, p.y] for p in poses]), "odom"
    )


@pytest.fixture(scope="module")
def simulated():
    run = simulate(SimulationSettings())
    ekf = BagRunner(EkfConfig()).run(run.bag)
    return run, ekf


def rmse(values: np.ndarray) -> float:
    return float(np.sqrt(np.mean(values**2)))


def test_ekf_beats_trilateration_and_odometry_against_truth(simulated):
    run, ekf = simulated
    start = ekf.start
    ekf_error = rmse(errors_to_truth(ekf.trajectory(), run.truth_t, run.truth))
    ls = beacon_trajectory(run.bag)
    ls_error = rmse(
        errors_to_truth(ls, run.truth_t[run.truth_t >= start], run.truth[run.truth_t >= start])
    )
    odom = align_on_start(odometry_trajectory(run.bag), ls, start, max_gap=0.3)
    odom_error = rmse(
        errors_to_truth(odom, run.truth_t[run.truth_t >= start], run.truth[run.truth_t >= start])
    )
    assert ekf_error < 0.6 * ls_error
    assert ekf_error < 0.6 * odom_error
    assert ekf_error < 0.1


def test_ekf_heading_tracks_truth(simulated):
    run, ekf = simulated
    states = np.array(ekf.states)
    truth_heading = np.interp(ekf.stamps, run.truth_t, np.unwrap(run.truth[:, 2]))
    error = np.angle(np.exp(1j * (states[:, 2] - truth_heading)))
    assert np.degrees(np.sqrt(np.mean(error**2))) < 5.0


def test_ekf_is_consistent_and_rejects_outliers(simulated):
    _, ekf = simulated
    accepted_nis = sum(u.result.accepted_nis for u in ekf.updates)
    accepted = sum(u.result.accepted for u in ekf.updates)
    dims = np.array([u.result.dimension for u in ekf.updates])
    rejected = [label for u in ekf.updates for label in u.result.rejected_labels]
    # simulated range noise 0.10 m < filter sigma 0.15 m, so NIS per dimension must be < 1
    assert 0.2 < accepted_nis / accepted < 1.0
    assert rejected.count("1419") >= 1  # the injected +2 m outliers are on anchor 1419
    assert len(rejected) < 0.05 * dims.sum()


def test_simple_variant_runs_on_simulation():
    run = simulate(SimulationSettings())
    ekf = BagRunner(EkfConfig(mode=ObservationMode.TAG_POSE)).run(run.bag)
    error = rmse(errors_to_truth(ekf.trajectory(), run.truth_t, run.truth))
    assert error < 0.1


def test_nis_is_near_one_when_filter_noise_matches_the_simulation():
    settings = SimulationSettings()
    config = EkfConfig()
    config.noise.range_sigma = settings.range_noise
    ekf = BagRunner(config).run(simulate(settings).bag)
    accepted_nis = sum(u.result.accepted_nis for u in ekf.updates)
    accepted = sum(u.result.accepted for u in ekf.updates)
    assert 0.8 < accepted_nis / accepted < 1.2
