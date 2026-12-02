"""Filter consistency from the normalized innovation squared (prep/README.md section 9)."""

from dataclasses import dataclass

import numpy as np
from scipy.stats import chi2

from .bag_runner import EkfRun


@dataclass(frozen=True)
class ConsistencyStats:
    name: str
    updates: int
    components: int
    rejected: int
    nis_per_dimension: float  # accepted components only; ~1 for a consistent filter
    inside_bound: float  # fraction of updates whose full (pre-gate) NIS is below the chi2 quantile
    init_after: float  # [s] from the first wheel message to initialization
    init_residual: float  # [m] residual of the initial rigid fit
    init_heading_sigma: float  # [rad]


def consistency_stats(run: EkfRun, first_stamp: float, probability: float) -> ConsistencyStats:
    nis = np.array([u.result.nis for u in run.updates])
    dims = np.array([u.result.dimension for u in run.updates])
    accepted = sum(u.result.accepted for u in run.updates)
    accepted_nis = sum(u.result.accepted_nis for u in run.updates)
    inside = nis <= chi2.ppf(probability, dims) if len(dims) else np.array([])
    pose = run.initial_pose
    return ConsistencyStats(
        run.name,
        len(run.updates),
        int(dims.sum()),
        int(dims.sum()) - accepted,
        accepted_nis / accepted if accepted else float("nan"),
        float(inside.mean()) if len(inside) else float("nan"),
        run.start - first_stamp,
        pose.residual_rms,
        float(np.sqrt(pose.covariance[2, 2])),
    )
