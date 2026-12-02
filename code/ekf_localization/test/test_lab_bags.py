"""Checks on the real lab bags (skipped when data/ has no bags)."""

import os

import numpy as np
import pytest

from beacon_localization.bag_reader import read_bag
from ekf_localization.comparison import BagComparator
from ekf_localization.config import ComparisonConfig, EkfConfig, ObservationMode
from ekf_localization.settings import per_mode

DATA = os.path.join(os.path.dirname(__file__), "..", "..", "..", "data")
BAGS = ("loc_5m_ret", "loc_square_left", "loc_square_right")

# RMSE to tag_pose [m] published in lab 3 (mobrob-l3-decawave/report/results/results.md)
LAB3_RMSE = {
    "loc_5m_ret": {
        "beacon LS (2d)": 0.278,
        "odom (robot)": 0.217,
        "odom (ours, ticks)": 0.216,
        "odom (ours, ticks calibrated)": 0.188,
        "odom (ours, velocity)": 0.206,
    },
    "loc_square_left": {
        "beacon LS (2d)": 0.315,
        "odom (robot)": 0.242,
        "odom (ours, ticks)": 0.226,
        "odom (ours, ticks calibrated)": 0.229,
        "odom (ours, velocity)": 0.240,
    },
    "loc_square_right": {
        "beacon LS (2d)": 0.200,
        "odom (robot)": 0.154,
        "odom (ours, ticks)": 0.149,
        "odom (ours, ticks calibrated)": 0.142,
        "odom (ours, velocity)": 0.153,
    },
}

pytestmark = pytest.mark.skipif(
    not all(os.path.isdir(os.path.join(DATA, b)) for b in BAGS), reason="lab bags not in data/"
)


@pytest.fixture(scope="module")
def compared():
    comparator = BagComparator(per_mode(EkfConfig()), ComparisonConfig())
    return {name: comparator.compare(name, read_bag(os.path.join(DATA, name))) for name in BAGS}


def rmse(values: np.ndarray) -> float:
    return float(np.sqrt(np.mean(values**2)))


@pytest.mark.parametrize("bag", BAGS)
def test_lab3_results_are_reproduced(compared, bag):
    for method, expected in LAB3_RMSE[bag].items():
        assert rmse(compared[bag].lab3_errors[method][1]) == pytest.approx(expected, abs=5e-4)


@pytest.mark.parametrize("bag", BAGS)
def test_both_filters_initialize_and_stay_finite(compared, bag):
    for run in compared[bag].runs.values():
        assert run.initial_pose is not None
        assert np.all(np.isfinite(run.states))
        assert np.all(np.linalg.eigvalsh(run.covariance_array()[:, :2, :2]) > 0)


@pytest.mark.parametrize("bag", BAGS)
def test_baseline_is_closer_to_tag_pose_than_trilateration(compared, bag):
    errors = compared[bag].errors
    assert rmse(errors["EKF baseline (ranges)"][1]) < rmse(errors["beacon LS (2d)"][1])


def test_modes_cover_both_variants():
    assert [c.mode for c in per_mode(EkfConfig())] == [
        ObservationMode.RANGES,
        ObservationMode.TAG_POSE,
    ]


def test_every_markdown_table_row_has_the_header_column_count(compared):
    from ekf_localization.report import full_report

    report = full_report(list(compared.values()), "settings")
    table_lines = [line for line in report.splitlines() if line.startswith("|")]
    blocks, current = [], []
    for line in report.splitlines():
        if line.startswith("|"):
            current.append(line)
        elif current:
            blocks.append(current)
            current = []
    assert table_lines
    for block in blocks + ([current] if current else []):
        widths = {line.count("|") for line in block}
        assert len(widths) == 1, block[0]
