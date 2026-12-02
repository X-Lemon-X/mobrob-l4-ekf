"""Compare both EKF variants with all lab 2/3 methods.

Usage: python3 -m ekf_localization.analyze BAG [BAG ...] --out DIR
"""

import argparse
import logging
import os

from beacon_localization.bag_reader import read_bag

from .comparison import BagComparator
from .config import ComparisonConfig
from .plots import ComparisonPlotter
from .report import full_report
from .settings import add_noise_arguments, base_config, describe, per_mode

logger = logging.getLogger(__name__)
REPORT_FILE = "results.md"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", help="bag directories (or .db3 files)")
    parser.add_argument("--out", default=ComparisonConfig.output_dir, help="output directory")
    add_noise_arguments(parser)
    return parser.parse_args()


def bag_name(path: str) -> str:
    return os.path.basename(os.path.normpath(path))


def write_results(named_bags: list, ekf_configs: list, comparison: ComparisonConfig) -> str:
    """named_bags: [(name, BagData)]. Saves figures and results.md, returns the report text."""
    comparator = BagComparator(ekf_configs, comparison)
    plotter = ComparisonPlotter(comparison, ekf_configs[0].gate.consistency_probability)
    compared = []
    for name, bag in named_bags:
        logger.info("comparing %s", name)
        result = comparator.compare(name, bag)
        plotter.save_all(result)
        compared.append(result)
    report = full_report(compared, describe(ekf_configs[0]))
    os.makedirs(comparison.output_dir, exist_ok=True)
    with open(os.path.join(comparison.output_dir, REPORT_FILE), "w") as handle:
        handle.write(report)
    return report


def main() -> None:
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    args = parse_args()
    comparison = ComparisonConfig(output_dir=args.out)
    named = [(bag_name(path), read_bag(path)) for path in args.bags]
    report = write_results(named, per_mode(base_config(args)), comparison)
    print(report)  # the report is the program's output, not a log message
    logger.info("written %s", os.path.join(comparison.output_dir, REPORT_FILE))


if __name__ == "__main__":
    main()
