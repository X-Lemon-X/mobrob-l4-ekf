"""Motion and observation models: kinematics and Jacobians against finite differences."""

import numpy as np
import pytest

from ekf_localization.motion_model import DiffDriveMotionModel, WheelStep
from ekf_localization.observation_models import PositionModel, RangeModel

WHEEL_BASE = 0.325
STEP = 1e-6


def numeric_jacobian(function, point: np.ndarray) -> np.ndarray:
    columns = []
    for i in range(len(point)):
        delta = np.zeros(len(point))
        delta[i] = STEP
        columns.append((function(point + delta) - function(point - delta)) / (2 * STEP))
    return np.array(columns).T


@pytest.fixture
def model():
    return DiffDriveMotionModel(WHEEL_BASE, wheel_noise=0.02)


def test_straight_motion_moves_along_heading(model):
    result = model.predict(np.array([1.0, 2.0, np.pi / 2]), WheelStep(0.1, 0.1))
    np.testing.assert_allclose(result.state, [1.0, 2.1, np.pi / 2], atol=1e-12)


def test_turn_in_place_changes_only_heading(model):
    arc = 0.25 * np.pi / 2 * WHEEL_BASE  # each wheel's arc for a 45 deg turn
    result = model.predict(np.array([1.0, 2.0, 0.0]), WheelStep(-arc, arc))
    np.testing.assert_allclose(result.state, [1.0, 2.0, np.pi / 4], atol=1e-12)


def test_heading_is_wrapped(model):
    result = model.predict(np.array([0.0, 0.0, 3.1]), WheelStep(-0.05, 0.05))
    assert -np.pi < result.state[2] <= np.pi


def test_no_process_noise_when_wheels_do_not_turn(model):
    result = model.predict(np.array([1.0, 2.0, 0.3]), WheelStep(0.0, 0.0))
    np.testing.assert_array_equal(result.process_noise, np.zeros((3, 3)))


def test_motion_jacobians_match_finite_differences(model):
    rng = np.random.default_rng(0)
    for _ in range(200):
        state = rng.uniform([-2, -2, -np.pi], [8, 9, np.pi])
        wheels = rng.uniform(-0.07, 0.07, 2)
        result = model.predict(state, WheelStep(*wheels))
        f_state = numeric_jacobian(lambda s, w=wheels: model.predict(s, WheelStep(*w)).state, state)
        f_wheels = numeric_jacobian(
            lambda w, s=state: model.predict(s, WheelStep(*w)).state, wheels
        )
        np.testing.assert_allclose(result.state_jacobian, f_state, atol=1e-7)
        np.testing.assert_allclose(result.noise_jacobian, f_wheels, atol=1e-7)


def test_range_model_prediction_and_jacobian():
    anchors = np.array([[0.0, 0.0, 1.6], [7.233, 0.0, 1.6], [-2.09, 7.228, 1.6]])
    model = RangeModel(tag_height=0.3, sigma=0.15)
    state = np.array([2.0, 1.0, 0.4])
    obs = model.observe(state, anchors, np.ones(3), ("a", "b", "c"))
    np.testing.assert_allclose(obs.predicted[0], np.sqrt(4 + 1 + 1.3**2))
    numeric = numeric_jacobian(
        lambda s: model.observe(s, anchors, np.ones(3), ("a", "b", "c")).predicted, state
    )
    np.testing.assert_allclose(obs.jacobian, numeric, atol=1e-8)
    np.testing.assert_allclose(obs.covariance, 0.15**2 * np.eye(3))


def test_position_model_selects_xy():
    obs = PositionModel(sigma=0.15).observe(np.array([2.0, 1.0, 0.4]), np.array([2.1, 1.05]))
    np.testing.assert_allclose(obs.innovation, [0.1, 0.05])
    np.testing.assert_array_equal(obs.jacobian, [[1, 0, 0], [0, 1, 0]])


def test_observation_subset_keeps_matching_rows():
    anchors = np.array([[0.0, 0.0, 1.6], [7.0, 0.0, 1.6], [0.0, 7.0, 1.6]])
    obs = RangeModel(0.3, 0.1).observe(np.zeros(3), anchors, np.ones(3), ("a", "b", "c"))
    part = obs.subset(np.array([True, False, True]))
    assert part.labels == ("a", "c")
    assert part.covariance.shape == (2, 2)
    np.testing.assert_array_equal(part.jacobian, obs.jacobian[[0, 2]])
