"""Initial pose from the rigid fit of dead reckoning to UWB positions."""

import numpy as np
import pytest

from ekf_localization.config import InitConfig
from ekf_localization.initializer import PoseInitializer

ROTATION = 0.7  # [rad] heading of the odometry frame in the global frame
OFFSET = np.array([3.0, 2.0])


def to_global(local_xy: np.ndarray) -> np.ndarray:
    c, s = np.cos(ROTATION), np.sin(ROTATION)
    return np.array([[c, -s], [s, c]]) @ local_xy + OFFSET


def local_path(count: int) -> list:
    """Dead-reckoned poses along a gentle arc starting at the origin."""
    return [np.array([0.3 * i, 0.02 * i**2, 0.04 * i]) for i in range(count)]


def test_not_ready_until_enough_fixes_and_distance():
    initializer = PoseInitializer(InitConfig(min_fixes=5, min_extent=1.0))
    for _ in range(10):  # robot standing still: many fixes, no extent
        initializer.add(to_global(np.zeros(2)), np.zeros(3))
    assert not initializer.is_ready()
    for pose in local_path(5)[1:]:
        initializer.add(to_global(pose[:2]), pose)
    assert initializer.is_ready()


def test_exact_fixes_give_exact_pose():
    initializer = PoseInitializer(InitConfig())
    poses = local_path(6)
    for pose in poses:
        initializer.add(to_global(pose[:2]), pose)
    result = initializer.solve(poses[-1])
    np.testing.assert_allclose(result.state[:2], to_global(poses[-1][:2]), atol=1e-9)
    assert result.state[2] == pytest.approx(poses[-1][2] + ROTATION, abs=1e-9)
    assert result.residual_rms == pytest.approx(0.0, abs=1e-9)
    np.testing.assert_allclose(np.sqrt(np.diag(result.covariance)), [0.1, 0.1, 0.05])  # floors


def test_noisy_fixes_give_realistic_uncertainty():
    rng = np.random.default_rng(3)
    initializer = PoseInitializer(InitConfig())
    poses = local_path(8)
    for pose in poses:
        initializer.add(to_global(pose[:2]) + rng.normal(0, 0.1, 2), pose)
    result = initializer.solve(poses[-1])
    heading_sigma = np.sqrt(result.covariance[2, 2])
    assert abs(result.state[2] - (poses[-1][2] + ROTATION)) < 3 * heading_sigma
    assert 0.05 < result.residual_rms < 0.2
