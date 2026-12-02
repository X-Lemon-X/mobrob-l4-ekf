"""Initial global pose from a rigid fit of dead-reckoned positions to UWB positions.

No sensor measures the heading in the global frame. While the robot drives,
odometry gives the path shape in its own frame and UWB gives the same path
in the global frame; the rotation between them is the heading
(prep/README.md section 6).
"""

from dataclasses import dataclass

import numpy as np

from beacon_localization.evaluation import rigid_transform_2d
from beacon_localization.odometry import wrap_angle

from .config import InitConfig

FITTED_PARAMETERS = 3  # rotation + 2D translation


@dataclass(frozen=True)
class InitialPose:
    state: np.ndarray
    covariance: np.ndarray
    residual_rms: float  # [m] per coordinate, after the fit
    fixes: int


class PoseInitializer:
    def __init__(self, config: InitConfig):
        self._config = config
        self._global = []  # UWB positions (x, y)
        self._local = []  # dead-reckoned positions (x, y) at the same times

    def add(self, global_xy: np.ndarray, local_pose: np.ndarray) -> None:
        self._global.append(np.asarray(global_xy, dtype=float)[:2])
        self._local.append(np.asarray(local_pose, dtype=float)[:2])

    def is_ready(self) -> bool:
        if len(self._local) < self._config.min_fixes:
            return False
        local = np.array(self._local)
        extent = np.max(np.linalg.norm(local - local[0], axis=1))
        return extent >= self._config.min_extent

    def solve(self, local_pose: np.ndarray) -> InitialPose:
        """Global pose of the robot whose dead-reckoned pose is local_pose."""
        local, target = np.array(self._local), np.array(self._global)
        rotation, offset = rigid_transform_2d(local, target)
        residuals = target - (local @ rotation.T + offset)
        rms = self._residual_rms(residuals)
        heading_offset = float(np.arctan2(rotation[1, 0], rotation[0, 0]))
        state = np.array(
            [*(rotation @ local_pose[:2] + offset), wrap_angle(local_pose[2] + heading_offset)]
        )
        return InitialPose(state, self._covariance(local, rms), rms, len(local))

    @staticmethod
    def _residual_rms(residuals: np.ndarray) -> float:
        degrees_of_freedom = max(residuals.size - FITTED_PARAMETERS, 1)
        return float(np.sqrt(np.sum(residuals**2) / degrees_of_freedom))

    def _covariance(self, local: np.ndarray, rms: float) -> np.ndarray:
        """Position std = fit residual; heading std = residual / lever arm (2D Procrustes)."""
        spread = np.sum((local - local.mean(axis=0)) ** 2)
        position_sigma = max(rms, self._config.position_sigma_floor)
        heading_sigma = max(rms / np.sqrt(spread), self._config.heading_sigma_floor)
        return np.diag([position_sigma**2, position_sigma**2, heading_sigma**2])
