"""Markdown tables of a comparison (per bag and a summary across bags)."""

import numpy as np

from beacon_localization.evaluation import error_stats

from .comparison import ComparedBag


def fmt(value: float, digits: int = 3) -> str:
    return "n/a" if value is None or np.isnan(value) else f"{value:.{digits}f}"


def table(rows: list, header: list) -> str:
    lines = ["| " + " | ".join(header) + " |", "|" + "---|" * len(header)]
    lines += ["| " + " | ".join(str(cell) for cell in row) + " |" for row in rows]
    return "\n".join(lines)


def _error_rows(errors: dict) -> list:
    rows = []
    for name, (_, values) in errors.items():
        s = error_stats(name, values)
        rows.append([name, s.samples, *(fmt(v) for v in (s.mean, s.rmse, s.median, s.p95, s.max))])
    return rows


def _crosscheck_rows(bag: ComparedBag) -> list:
    return [
        [
            c.name,
            c.samples,
            fmt(c.rmse),
            fmt(c.p95),
            fmt(c.max),
            f"{c.best_lag:+.2f}",
            fmt(c.rmse_at_best_lag),
        ]
        for c in bag.crosschecks
    ]


def _range_rows(bag: ComparedBag) -> list:
    return [
        [s.name, s.ranges, fmt(s.rmse), fmt(s.median_abs), fmt(s.p95_abs)] for s in bag.range_stats
    ]


def _consistency_rows(bag: ComparedBag) -> list:
    return [
        [
            c.name,
            f"{c.init_after:.1f}",
            fmt(c.init_residual),
            fmt(np.degrees(c.init_heading_sigma), 1),
            c.updates,
            f"{c.rejected}/{c.components}",
            fmt(c.nis_per_dimension, 2),
            fmt(100 * c.inside_bound, 1),
        ]
        for c in bag.consistency
    ]


def _gap_rows(bag: ComparedBag) -> list:
    return [[f"{g.start:.1f}", f"{g.duration:.1f}", f"{g.odom_distance:.2f}"] for g in bag.gaps]


def bag_section(bag: ComparedBag) -> str:
    start = bag.eval_start - bag.first_stamp
    return "\n\n".join(
        [
            f"## {bag.name}",
            f"![trajectories]({bag.name}_xy.png)\n\n![errors]({bag.name}_error.png)\n\n"
            f"![filter]({bag.name}_filter.png)",
            f"Scored from EKF initialization on (t >= {start:.1f} s).",
            "### Distance to `tag_pose` [m]",
            "`tag_pose` is not ground truth: it lags 0.2-0.5 s. The simple EKF is corrected by "
            "`tag_pose` itself, so its distance to it is partly circular.",
            table(
                _error_rows(bag.errors),
                ["method", "samples", "mean", "RMSE", "median", "p95", "max"],
            ),
            "### Cross-check against calibrated wheel odometry [m]",
            "Rigid-aligned to each method; lag > 0 means the method is behind the odometry. "
            "The EKFs use wheel velocities themselves, so a low value here shows smoothness, "
            "not accuracy.",
            table(
                _crosscheck_rows(bag),
                ["method", "samples", "RMSE", "p95", "max", "best lag [s]", "RMSE at lag"],
            ),
            "### Prediction of the next range set [m]",
            "Residual r_i - |p - a_i| with p = the method's last position before the range set "
            "arrived, so no method has used the ranges it is scored on.",
            table(_range_rows(bag), ["method", "ranges", "RMSE", "median abs(r)", "p95 abs(r)"]),
            "### Filter consistency",
            table(
                _consistency_rows(bag),
                [
                    "filter",
                    "init at [s]",
                    "init fit residual [m]",
                    "init σθ [deg]",
                    "updates",
                    "rejected",
                    "NIS / dim",
                    "NIS inside 95 % [%]",
                ],
            ),
            "### Gaps without a new range set",
            table(_gap_rows(bag), ["start [s]", "duration [s]", "robot drove [m]"])
            if bag.gaps
            else "none",
            "### Lab 3 metric for reference (whole run, odometry with whole-run fit) [m]",
            table(
                _error_rows(bag.lab3_errors),
                ["method", "samples", "mean", "RMSE", "median", "p95", "max"],
            ),
        ]
    )


def _rmse(values) -> float:
    return float(np.sqrt(np.mean(values**2))) if len(values) else float("nan")


def summary_section(bags: list) -> str:
    """Methods x bags: RMSE to tag_pose, cross-check max, range prediction RMSE."""
    names = list(bags[0].errors)
    header = ["method"] + [b.name for b in bags]
    errors = [[n] + [fmt(_rmse(b.errors[n][1])) for b in bags] for n in names]
    ranges = [
        [s.name] + [fmt(next(r.rmse for r in b.range_stats if r.name == s.name)) for b in bags]
        for s in bags[0].range_stats
    ]
    cross = [[c.name] + [_cross_cell(b, c.name) for b in bags] for c in bags[0].crosschecks]
    return "\n\n".join(
        [
            "## Summary",
            "### RMSE to `tag_pose` [m] (from EKF initialization on)",
            table(errors, header),
            "### Max distance to calibrated wheel odometry [m] / best lag [s]",
            table(cross, header),
            "### RMSE of the next-range-set prediction [m]",
            table(ranges, header),
        ]
    )


def _cross_cell(bag: ComparedBag, name: str) -> str:
    check = next(c for c in bag.crosschecks if c.name == name)
    return f"{fmt(check.max)} / {check.best_lag:+.2f}"


def full_report(bags: list, settings: str) -> str:
    return (
        "\n\n".join(
            ["# EKF results", settings, summary_section(bags)] + [bag_section(b) for b in bags]
        )
        + "\n"
    )
