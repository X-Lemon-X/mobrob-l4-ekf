"""EKF steps against the worked example in prep/README.md section 8, and the gates."""

import numpy as np
import pytest

from ekf_localization.gating import ComponentGate, JointGate
from ekf_localization.kalman_filter import ExtendedKalmanFilter
from ekf_localization.motion_model import DiffDriveMotionModel, WheelStep
from ekf_localization.observation_models import PositionModel, RangeModel

ANCHORS = np.array([[0.0, 0.0, 1.6], [7.233, 0.0, 1.6]])
TOLERANCE = 6e-6  # the README prints 5 decimals


@pytest.fixture
def predicted_filter():
    ekf = ExtendedKalmanFilter(np.array([2.0, 1.0, np.radians(30)]), np.diag([0.01, 0.01, 0.01]))
    model = DiffDriveMotionModel(wheel_base=0.325, wheel_noise=0.02)
    ekf.predict(model.predict(ekf.state, WheelStep(0.028, 0.032)))
    return ekf


def test_prediction_matches_worked_example(predicted_filter):
    np.testing.assert_allclose(predicted_filter.state, [2.02589, 1.01516, 0.53591], atol=TOLERANCE)
    expected = [[0.01001, 0, -0.00015], [0, 0.01001, 0.00026], [-0.00015, 0.00026, 0.01023]]
    np.testing.assert_allclose(predicted_filter.covariance, expected, atol=TOLERANCE)


def test_range_update_matches_worked_example(predicted_filter):
    obs = RangeModel(0.3, 0.15).observe(
        predicted_filter.state, ANCHORS, np.array([2.65, 5.30]), ("1419", "0FB6")
    )
    np.testing.assert_allclose(obs.innovation, [0.03757, -0.16210], atol=TOLERANCE)
    result = predicted_filter.update(obs, ComponentGate(0.99))
    assert result.accepted == 2
    np.testing.assert_allclose(predicted_filter.state, [2.07505, 1.00627, 0.53493], atol=TOLERANCE)
    np.testing.assert_allclose(
        np.diag(predicted_filter.covariance), [0.00600, 0.00926, 0.01023], atol=TOLERANCE
    )


def test_position_update_matches_worked_example(predicted_filter):
    obs = PositionModel(0.15).observe(predicted_filter.state, np.array([2.10, 1.05]))
    result = predicted_filter.update(obs, JointGate(0.99, 2))
    assert result.nis == pytest.approx(0.206, abs=1e-3)
    np.testing.assert_allclose(predicted_filter.state, [2.04870, 1.02588, 0.53584], atol=TOLERANCE)
    np.testing.assert_allclose(
        np.diag(predicted_filter.covariance), [0.00693, 0.00693, 0.01022], atol=TOLERANCE
    )


def test_covariance_stays_symmetric_positive_definite(predicted_filter):
    model = RangeModel(0.3, 0.15)
    for _ in range(50):
        obs = model.observe(predicted_filter.state, ANCHORS, np.array([2.6, 5.4]), ("a", "b"))
        predicted_filter.update(obs, ComponentGate(0.99))
    covariance = predicted_filter.covariance
    np.testing.assert_allclose(covariance, covariance.T, atol=1e-15)
    assert np.all(np.linalg.eigvalsh(covariance) > 0)


def test_gate_thresholds_are_chi_square_quantiles():
    assert ComponentGate(0.99).threshold == pytest.approx(6.635, abs=1e-3)
    assert JointGate(0.99, 2).threshold == pytest.approx(9.210, abs=1e-3)


def test_component_gate_rejects_only_the_outlier(predicted_filter):
    state_before = predicted_filter.state.copy()
    obs = RangeModel(0.3, 0.15).observe(
        predicted_filter.state, ANCHORS, np.array([2.65 + 2.0, 5.30]), ("1419", "0FB6")
    )
    result = predicted_filter.update(obs, ComponentGate(0.99))
    assert result.rejected_labels == ("1419",)
    assert result.accepted == 1
    assert result.dimension == 2  # NIS is reported for the whole set, before gating
    assert result.nis > result.accepted_nis > 0.0
    assert not np.allclose(predicted_filter.state, state_before)


def test_joint_gate_rejects_whole_position(predicted_filter):
    state_before = predicted_filter.state.copy()
    obs = PositionModel(0.15).observe(predicted_filter.state, np.array([4.0, 1.0]))
    result = predicted_filter.update(obs, JointGate(0.99, 2))
    assert result.accepted == 0
    np.testing.assert_array_equal(predicted_filter.state, state_before)
