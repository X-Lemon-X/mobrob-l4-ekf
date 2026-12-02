"""Noise parameter sweep (T3): one parameter set for all bags, judged by consistency.

Usage: python3 -m ekf_localization.sweep BAG [BAG ...] [--out FILE]
"""

import argparse
import copy
import itertools
from dataclasses import dataclass

import numpy as np

from beacon_localization.bag_reader import read_bag

from .analyze import bag_name
from .bag_runner import METHOD_NAMES
from .comparison import BagComparator
from .config import ComparisonConfig, EkfConfig, ObservationMode
from .report import fmt, table


@dataclass(frozen=True)
class SweepGrid:
    """Values tried; the defaults of NoiseConfig are inside each list."""

    measurement_sigmas: tuple = (0.10, 0.15, 0.20, 0.30)  # [m] range or tag_pose std
    wheel_noises: tuple = (0.01, 0.02, 0.05, 0.10)  # k [m^0.5]


MEASUREMENT_FIELD = {
    ObservationMode.RANGES: "range_sigma",
    ObservationMode.TAG_POSE: "position_sigma",
}
HEADER = [
    "σ meas. [m]",
    "k [m^0.5]",
    "NIS / dim",
    "NIS inside 95 % [%]",
    "rejected [%]",
    "RMSE to tag_pose [m]",
    "range prediction RMSE [m]",
    "max to odometry [m]",
]


def _variant(mode: ObservationMode, sigma: float, wheel_noise: float) -> EkfConfig:
    config = EkfConfig(mode=mode)
    setattr(config.noise, MEASUREMENT_FIELD[mode], sigma)
    config.noise.wheel_noise = wheel_noise
    return config


def _row(config: EkfConfig, named_bags: list, comparison: ComparisonConfig) -> list:
    name = METHOD_NAMES[config.mode]
    comparator = BagComparator([config], comparison)
    bags = [comparator.compare(bag_label, bag) for bag_label, bag in named_bags]
    consistency = [next(c for c in b.consistency if c.name == name) for b in bags]
    errors = np.concatenate([b.errors[name][1] for b in bags])
    ranges = [next(s for s in b.range_stats if s.name == name) for b in bags]
    cross = [next(c for c in b.crosschecks if c.name == name) for b in bags]
    rejected = sum(c.rejected for c in consistency) / sum(c.components for c in consistency)
    return [
        getattr(config.noise, MEASUREMENT_FIELD[config.mode]),
        config.noise.wheel_noise,
        fmt(np.mean([c.nis_per_dimension for c in consistency]), 2),
        fmt(100 * np.mean([c.inside_bound for c in consistency]), 1),
        fmt(100 * rejected, 1),
        fmt(np.sqrt(np.mean(errors**2))),
        fmt(np.sqrt(np.mean([s.rmse**2 for s in ranges]))),
        fmt(max(c.max for c in cross)),
    ]


def sweep(named_bags: list, grid: SweepGrid, comparison: ComparisonConfig) -> str:
    sections = ["# Noise sweep", "Averaged over: " + ", ".join(n for n, _ in named_bags)]
    for mode in ObservationMode:
        rows = [
            _row(_variant(mode, sigma, k), named_bags, comparison)
            for sigma, k in itertools.product(grid.measurement_sigmas, grid.wheel_noises)
        ]
        sections += [f"## {METHOD_NAMES[mode]}", table(rows, HEADER)]
    return "\n\n".join(sections) + "\n"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+")
    parser.add_argument("--out", default=None, help="markdown file to write")
    args = parser.parse_args()
    named = [(bag_name(path), read_bag(path)) for path in args.bags]
    text = sweep(named, SweepGrid(), copy.deepcopy(ComparisonConfig()))
    print(text)  # the table is the program's output
    if args.out:
        with open(args.out, "w") as handle:
            handle.write(text)


if __name__ == "__main__":
    main()
