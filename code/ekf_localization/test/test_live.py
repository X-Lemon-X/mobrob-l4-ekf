"""Live view logic without ROS: the tracker on a simulated run, the window off-screen."""

import matplotlib

matplotlib.use("Agg")

import numpy as np  # noqa: E402
from sim_helpers import SimulationSettings, simulate  # noqa: E402

from ekf_localization.config import EkfConfig, LivePlotConfig  # noqa: E402
from ekf_localization.live_odometry import ODOMETRY_NAMES, ROBOT_ODOM  # noqa: E402
from ekf_localization.live_tracker import BASELINE, BEACON, SIMPLE, TAG_POSE, LiveTracker  # noqa: E402
from ekf_localization.live_view import LiveView  # noqa: E402

HANDLERS = {
    "joint_states": "on_wheels",
    "tag_status": "on_status",
    "tag_pose": "on_tag",
    "odom": "on_odom",
}
MAX_SYNC_GAP = 0.3


def feed_simulation(tracker: LiveTracker):
    """All four topics in stamp order, as a live subscriber would receive them."""
    run = simulate(SimulationSettings(laps=1))
    bag = run.bag
    events = []
    for topic, handler in HANDLERS.items():
        events += [(m.stamp, i, handler, m) for i, m in enumerate(getattr(bag, topic))]
    for _, _, handler, msg in sorted(events, key=lambda e: (e[0], e[2] != "on_wheels")):
        getattr(tracker, handler)(msg)
    return run


def test_tracker_runs_all_methods():
    tracker = LiveTracker(EkfConfig(), MAX_SYNC_GAP)
    feed_simulation(tracker)
    data = tracker.snapshot()
    assert len(data.anchors) == 4
    for name in (TAG_POSE, BEACON, BASELINE, SIMPLE):
        assert len(data.paths[name]) > 10, name
    assert set(data.filters) == {BASELINE, SIMPLE}
    assert data.status.startswith("baseline EKF")
    last_error = data.errors[BASELINE][-1][1]
    assert last_error < 0.3


def test_snapshot_is_independent_of_tracker():
    tracker = LiveTracker(EkfConfig(), MAX_SYNC_GAP)
    feed_simulation(tracker)
    data = tracker.snapshot()
    data.paths[BASELINE].clear()
    assert tracker.data.paths[BASELINE]


def test_view_draws_a_snapshot(tmp_path):
    tracker = LiveTracker(EkfConfig(), MAX_SYNC_GAP)
    feed_simulation(tracker)
    view = LiveView("sim", LivePlotConfig())
    view.update(tracker.snapshot())
    view.update(tracker.snapshot())  # redraw replaces, not duplicates, ellipses and arrows
    assert len(view.filter_artists) == 4
    assert len(view.lines[("map", ROBOT_ODOM)].get_xdata()) > 0
    path = tmp_path / "live.png"
    view.save(str(path))
    assert path.stat().st_size > 0
    x_data = view.lines[("map", BASELINE)].get_xdata()
    assert np.all(np.isfinite(x_data))


def test_odometries_are_aligned_when_the_baseline_starts():
    tracker = LiveTracker(EkfConfig(), MAX_SYNC_GAP)
    run = feed_simulation(tracker)
    data = tracker.snapshot()
    for name in ODOMETRY_NAMES:
        assert len(data.paths[name]) == len(run.bag.joint_states), name
        assert data.errors[name], name
    # the simulated robot odometry is perfect, so after the start fit it must lie on the truth
    robot = np.array(data.paths[ROBOT_ODOM])
    error = np.hypot(robot[:, 0] - run.truth[:, 0], robot[:, 1] - run.truth[:, 1])
    assert np.max(error) < 0.15


def test_odometries_are_not_drawn_before_the_ekf_starts():
    tracker = LiveTracker(EkfConfig(), MAX_SYNC_GAP)
    bag = simulate(SimulationSettings(laps=1)).bag
    for msg in bag.joint_states[:20]:  # robot still standing, no UWB yet
        tracker.on_wheels(msg)
    data = tracker.snapshot()
    assert all(name not in data.paths for name in ODOMETRY_NAMES)
