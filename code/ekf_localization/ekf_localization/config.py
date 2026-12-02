"""All EKF parameters in one place. Values and their origin: prep/README.md section 7."""

from dataclasses import dataclass, field
from enum import StrEnum

from beacon_localization.config import EvaluationConfig, LocalizationConfig, OdometryConfig


class ObservationMode(StrEnum):
    """Which UWB output corrects the filter."""

    RANGES = "ranges"  # baseline, variant 2: raw ranges from tag_status
    TAG_POSE = "tag_pose"  # simple, variant 1: built-in position from tag_pose


@dataclass
class NoiseConfig:
    """Process and measurement noise."""

    wheel_noise: float = 0.02  # k [m^0.5]: std of one wheel's distance = k * sqrt(|ds|)
    range_sigma: float = 0.15  # [m] std of one UWB range
    position_sigma: float = 0.15  # [m] std of tag_pose x and y


@dataclass
class InitConfig:
    """When and how the global pose (incl. heading) is first estimated."""

    min_fixes: int = 5  # UWB positions needed for the rigid fit
    min_extent: float = 1.0  # [m] the fixes must span this much driven distance
    position_sigma_floor: float = 0.1  # [m] lower bound of the initial position std
    heading_sigma_floor: float = 0.05  # [rad] lower bound of the initial heading std


@dataclass
class GateConfig:
    """Chi-square outlier gate on the normalized innovation squared."""

    probability: float = 0.99  # measurements outside this chi-square quantile are rejected
    consistency_probability: float = 0.95  # NIS bound used to judge filter consistency


@dataclass
class EkfConfig:
    mode: ObservationMode = ObservationMode.RANGES
    noise: NoiseConfig = field(default_factory=NoiseConfig)
    init: InitConfig = field(default_factory=InitConfig)
    gate: GateConfig = field(default_factory=GateConfig)
    localization: LocalizationConfig = field(default_factory=LocalizationConfig)
    odometry: OdometryConfig = field(default_factory=OdometryConfig)


@dataclass
class ComparisonConfig:
    """How the methods are compared (see prep/README.md section 9)."""

    evaluation: EvaluationConfig = field(default_factory=EvaluationConfig)
    output_dir: str = "results"
    ellipse_spacing: float = 1.0  # [m] driven distance between covariance ellipses in plots
    ellipse_sigma: float = 2.0  # ellipse size in standard deviations


@dataclass
class LivePlotConfig:
    """Live matplotlib view (live_plot node)."""

    refresh_period: float = 0.2  # [s] between redraws
    ellipse_sigma: float = 2.0  # size of the current covariance ellipse in standard deviations
    heading_arrow: float = 0.4  # [m] length of the arrow showing the EKF heading
