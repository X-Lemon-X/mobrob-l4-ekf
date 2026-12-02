"""Figures: trajectories with covariance ellipses, errors over time, filter state."""

import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402  (backend must be chosen before pyplot)
import numpy as np  # noqa: E402
from matplotlib.patches import Ellipse  # noqa: E402
from scipy.stats import chi2  # noqa: E402

from .comparison import REFERENCE, START_FIT, ComparedBag  # noqa: E402
from .config import ComparisonConfig  # noqa: E402
from .styles import style_for  # noqa: E402

CALIBRATED = "odom (ours, ticks calibrated)"
# name prefixes, in drawing order (the beacon LS name contains the solver mode)
TRAJECTORY_METHODS = (
    REFERENCE,
    "beacon LS",
    CALIBRATED + START_FIT,
    "EKF simple (tag_pose)",
    "EKF baseline (ranges)",
)
ERROR_METHODS = TRAJECTORY_METHODS[1:]
ELLIPSE_RUN = "EKF baseline (ranges)"
DEGREES_PER_RADIAN = 180.0 / np.pi


def _matching(names, prefixes) -> list:
    return [name for prefix in prefixes for name in names if name.startswith(prefix)]


class ComparisonPlotter:
    def __init__(self, config: ComparisonConfig, consistency_probability: float):
        self._config = config
        self._probability = consistency_probability

    def save_all(self, bag: ComparedBag) -> None:
        out = self._config.output_dir
        self.trajectories(bag, os.path.join(out, f"{bag.name}_xy.png"))
        self.errors(bag, os.path.join(out, f"{bag.name}_error.png"))
        self.filter_state(bag, os.path.join(out, f"{bag.name}_filter.png"))

    def trajectories(self, bag: ComparedBag, path: str) -> None:
        fig, ax = plt.subplots(figsize=(8, 8))
        for anchor_id, x, y in bag.anchors:
            ax.plot(x, y, "b^", markersize=10)
            ax.annotate(anchor_id, (x, y), textcoords="offset points", xytext=(5, 5))
        for name in _matching(bag.trajectories, TRAJECTORY_METHODS):
            traj = bag.trajectories[name]
            ax.plot(traj.xy[:, 0], traj.xy[:, 1], label=name, **style_for(name))
        if ELLIPSE_RUN in bag.runs:
            self._ellipses(ax, bag.runs[ELLIPSE_RUN])
        _finish(ax, bag.name, "x [m]", "y [m]")
        ax.axis("equal")
        _save(fig, path)

    def _ellipses(self, ax, run) -> None:
        states, covariances = np.array(run.states), run.covariance_array()
        driven = np.concatenate(
            [[0.0], np.cumsum(np.linalg.norm(np.diff(states[:, :2], axis=0), axis=1))]
        )
        marks = np.searchsorted(driven, np.arange(0.0, driven[-1], self._config.ellipse_spacing))
        ax.plot(*states[0, :2], "ko", markersize=8, fillstyle="none", label="EKF initialization")
        for index in marks:
            ax.add_patch(self._ellipse(states[index, :2], covariances[index, :2, :2]))

    def _ellipse(self, centre, covariance) -> Ellipse:
        values, vectors = np.linalg.eigh(covariance)
        angle = np.degrees(np.arctan2(vectors[1, 1], vectors[0, 1]))
        width, height = 2.0 * self._config.ellipse_sigma * np.sqrt(values[::-1])
        return Ellipse(
            centre,
            width,
            height,
            angle=angle,
            fill=False,
            color=style_for(ELLIPSE_RUN)["color"],
            linewidth=1,
        )

    def errors(self, bag: ComparedBag, path: str) -> None:
        fig, ax = plt.subplots(figsize=(10, 4))
        _shade_gaps(ax, bag)
        for name in _matching(bag.errors, ERROR_METHODS):
            times, values = bag.errors[name]
            ax.plot(times - bag.first_stamp, values, label=name, **style_for(name))
        _finish(ax, bag.name, "t [s]", "distance to tag_pose [m]")
        _save(fig, path)

    def filter_state(self, bag: ComparedBag, path: str) -> None:
        fig, (sigma_ax, nis_ax) = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
        _shade_gaps(sigma_ax, bag)
        for run in bag.runs.values():
            times = np.array(run.stamps) - bag.first_stamp
            sigmas = np.sqrt(np.diagonal(run.covariance_array(), axis1=1, axis2=2))
            style = style_for(run.name)
            sigma_ax.plot(
                times,
                np.hypot(sigmas[:, 0], sigmas[:, 1]),
                color=style["color"],
                label=f"{run.name} σxy [m]",
            )
            sigma_ax.plot(
                times,
                sigmas[:, 2],
                color=style["color"],
                linestyle=":",
                label=f"{run.name} σθ [rad]",
            )
            self._nis(nis_ax, run, bag.first_stamp, style["color"])
        _finish(sigma_ax, bag.name, "", "standard deviation")
        _finish(nis_ax, "", "t [s]", "NIS / dimension")
        _save(fig, path)

    def _nis(self, ax, run, first_stamp: float, color: str) -> None:
        times = np.array([u.stamp for u in run.updates]) - first_stamp
        dims = np.array([u.result.dimension for u in run.updates])
        nis = np.array([u.result.nis for u in run.updates]) / dims  # before gating: outliers show
        ax.plot(times, nis, ".", color=color, label=run.name)
        bound = chi2.ppf(self._probability, dims) / dims
        label = f"{run.name} {100 * self._probability:.0f} % bound"
        ax.plot(times, bound, "_", color=color, alpha=0.5, label=label)


def _shade_gaps(ax, bag: ComparedBag) -> None:
    for gap in bag.gaps:
        ax.axvspan(gap.start, gap.start + gap.duration, color="grey", alpha=0.15, linewidth=0)


def _finish(ax, title: str, xlabel: str, ylabel: str) -> None:
    ax.set_title(title)
    ax.set_xlabel(xlabel)
    ax.set_ylabel(ylabel)
    ax.grid(True)
    ax.legend(fontsize=8)


def _save(fig, path: str) -> None:
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)
