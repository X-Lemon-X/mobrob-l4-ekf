"""Matplotlib window for the live_plot node (runs in the main thread)."""

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Ellipse

from .config import LivePlotConfig
from .live_odometry import ODOMETRY_NAMES
from .live_tracker import BASELINE, BEACON, SIMPLE, TAG_POSE, LiveData
from .styles import style_for

MAP_METHODS = (TAG_POSE, BEACON, *ODOMETRY_NAMES, SIMPLE, BASELINE)
ERROR_METHODS = (BEACON, *ODOMETRY_NAMES, SIMPLE, BASELINE)
FILTERS = (BASELINE, SIMPLE)
LAB3_BEACON_STYLE = "beacon LS"  # lab 3 style key for the trilateration


def _style(name: str) -> dict:
    return style_for(LAB3_BEACON_STYLE if name == BEACON else name)


class LiveView:
    """Global map (left), distance to tag_pose and filter sigmas (right)."""

    def __init__(self, robot: str, config: LivePlotConfig):
        self._config = config
        plt.ion()
        self.fig = plt.figure(f"EKF live – {robot}", figsize=(14, 8))
        grid = self.fig.add_gridspec(2, 2, width_ratios=[3, 2])
        self.ax_map = self.fig.add_subplot(grid[:, 0])
        self.ax_err = self.fig.add_subplot(grid[0, 1])
        self.ax_sigma = self.fig.add_subplot(grid[1, 1], sharex=self.ax_err)
        self._setup_axes()
        self.lines = self._create_lines()
        self.anchor_artists: list = []
        self.filter_artists: list = []
        self.fig.tight_layout(rect=(0, 0, 1, 0.95))

    def _setup_axes(self) -> None:
        self.ax_map.set_title("global frame (odometry aligned when the baseline EKF starts)")
        self.ax_map.set_xlabel("x [m]")
        self.ax_map.set_ylabel("y [m]")
        self.ax_map.set_aspect("equal", adjustable="datalim")
        self.ax_err.set_ylabel("distance to tag_pose [m]")
        self.ax_sigma.set_ylabel("σxy [m] (solid), σθ [rad] (dotted)")
        self.ax_sigma.set_xlabel("t [s]")
        for ax in (self.ax_map, self.ax_err, self.ax_sigma):
            ax.grid(True)

    def _create_lines(self) -> dict:
        lines = {}
        for name in MAP_METHODS:
            lines[("map", name)] = self.ax_map.plot([], [], label=name, **_style(name))[0]
        for name in ERROR_METHODS:
            style = _style(name)
            lines[("err", name)] = self.ax_err.plot(
                [], [], label=name, color=style["color"], linestyle=style.get("linestyle", "-")
            )[0]
        for name in FILTERS:
            color = _style(name)["color"]
            lines[("sxy", name)] = self.ax_sigma.plot([], [], color=color, label=name)[0]
            lines[("sth", name)] = self.ax_sigma.plot([], [], color=color, linestyle=":")[0]
        for ax in (self.ax_map, self.ax_err, self.ax_sigma):
            ax.legend(loc="upper right", fontsize=8)
        return lines

    def is_open(self) -> bool:
        return plt.fignum_exists(self.fig.number)

    def update(self, data: LiveData) -> None:
        self._draw_anchors(data.anchors)
        for name, path in data.paths.items():
            _set(self.lines.get(("map", name)), path)
        for name, errors in data.errors.items():
            _set(self.lines.get(("err", name)), errors)
        for name, sigmas in data.sigmas.items():
            _set(self.lines[("sxy", name)], [(t, s) for t, s, _ in sigmas])
            _set(self.lines[("sth", name)], [(t, s) for t, _, s in sigmas])
        self._draw_filters(data)
        for ax in (self.ax_map, self.ax_err, self.ax_sigma):
            ax.relim()
            ax.autoscale_view()
        self.fig.suptitle(data.status, fontsize=10, family="monospace")

    def _draw_anchors(self, anchors: dict) -> None:
        if len(self.anchor_artists) == 2 * len(anchors):
            return
        for artist in self.anchor_artists:
            artist.remove()
        self.anchor_artists = []
        for anchor_id, (x, y) in anchors.items():
            self.anchor_artists += self.ax_map.plot(x, y, "b^", markersize=10)
            self.anchor_artists.append(
                self.ax_map.annotate(anchor_id, (x, y), textcoords="offset points", xytext=(5, 5))
            )

    def _draw_filters(self, data: LiveData) -> None:
        """Current covariance ellipse and heading arrow of each EKF."""
        for artist in self.filter_artists:
            artist.remove()
        self.filter_artists = []
        for name, view in data.filters.items():
            color = _style(name)["color"]
            ellipse = self._ellipse(view.state[:2], view.covariance[:2, :2], color)
            self.filter_artists.append(self.ax_map.add_patch(ellipse))
            self.filter_artists.append(self._arrow(view.state, color))

    def _ellipse(self, centre, covariance, color: str) -> Ellipse:
        values, vectors = np.linalg.eigh(covariance)
        angle = np.degrees(np.arctan2(vectors[1, 1], vectors[0, 1]))
        width, height = 2.0 * self._config.ellipse_sigma * np.sqrt(values[::-1])
        return Ellipse(centre, width, height, angle=angle, fill=False, color=color, linewidth=1.5)

    def _arrow(self, state, color: str):
        length = self._config.heading_arrow
        dx, dy = length * np.cos(state[2]), length * np.sin(state[2])
        return self.ax_map.annotate(
            "",
            xy=(state[0] + dx, state[1] + dy),
            xytext=(state[0], state[1]),
            arrowprops=dict(arrowstyle="->", color=color, linewidth=2),
        )

    def save(self, path: str) -> None:
        self.fig.savefig(path, dpi=120)

    @staticmethod
    def pause(seconds: float) -> None:
        plt.pause(seconds)


def _set(line, points: list) -> None:
    if line is None or not points:
        return
    xs, ys = zip(*points, strict=True)
    line.set_data(xs, ys)
