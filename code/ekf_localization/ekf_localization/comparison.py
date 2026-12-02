"""Compares the EKF runs with every lab 2/3 method on one bag.

Fairness rules (prep/README.md section 9):
- all methods are scored on the same interval, from EKF initialization on;
- odometry is shown twice: aligned on the start window only (what an online
  method knows) and with the optimistic whole-run fit used in lab 3.
"""

from dataclasses import dataclass, field

from beacon_localization.bag_reader import BagData
from beacon_localization.config import AppConfig
from beacon_localization.crosscheck import crosscheck, measurement_gaps
from beacon_localization.evaluation import align_to, errors_against
from beacon_localization.trajectories import all_trajectories

from .bag_runner import BagRunner
from .config import ComparisonConfig, EkfConfig
from .consistency import consistency_stats
from .range_prediction import new_range_sets, range_prediction_stats, range_residuals
from .trajectory_tools import align_on_start, renamed, resample, window

REFERENCE = "tag_pose (built-in)"
START_FIT = " [start fit]"
WHOLE_RUN_FIT = " [whole-run fit]"
ODOMETRY_FRAME = "odom"


@dataclass
class ComparedBag:
    name: str
    first_stamp: float
    eval_start: float
    anchors: list
    trajectories: dict  # name -> Trajectory in the global frame (full length)
    runs: dict  # name -> EkfRun
    errors: dict = field(default_factory=dict)  # name -> (times, distance to tag_pose), window
    lab3_errors: dict = field(default_factory=dict)  # lab 3 metric: whole run, whole-run fit
    crosschecks: list = field(default_factory=list)
    range_stats: list = field(default_factory=list)
    consistency: list = field(default_factory=list)
    gaps: list = field(default_factory=list)


def lab3_config(ekf_config: EkfConfig, comparison: ComparisonConfig) -> AppConfig:
    return AppConfig(ekf_config.localization, ekf_config.odometry, comparison.evaluation)


class BagComparator:
    def __init__(self, ekf_configs: list, comparison: ComparisonConfig):
        self._ekf_configs = ekf_configs
        self._comparison = comparison
        self._lab3 = lab3_config(ekf_configs[0], comparison)

    @property
    def _max_gap(self) -> float:
        return self._comparison.evaluation.max_sync_gap

    def compare(self, name: str, bag: BagData) -> ComparedBag:
        runs = {run.name: run for run in (BagRunner(c).run(bag) for c in self._ekf_configs)}
        lab3 = all_trajectories(bag, self._lab3)
        eval_start = max(run.start for run in runs.values())
        result = ComparedBag(
            name,
            bag.joint_states[0].stamp,
            eval_start,
            _anchors(bag),
            self._global_trajectories(lab3, runs, eval_start),
            runs,
        )
        self._score(result, bag, lab3)
        return result

    def _global_trajectories(self, lab3: dict, runs: dict, eval_start: float) -> dict:
        reference = lab3[REFERENCE]
        beacon = next(t for t in lab3.values() if t.frame == "global" and t.name != REFERENCE)
        result = {n: t for n, t in lab3.items() if t.frame != ODOMETRY_FRAME}
        result.update({n: run.trajectory() for n, run in runs.items()})
        for odom in (t for t in lab3.values() if t.frame == ODOMETRY_FRAME):
            start = align_on_start(odom, beacon, eval_start, self._max_gap)
            whole = align_to(odom, reference, self._max_gap)
            result[odom.name + START_FIT] = renamed(start, odom.name + START_FIT, start.frame)
            result[odom.name + WHOLE_RUN_FIT] = renamed(
                whole, odom.name + WHOLE_RUN_FIT, whole.frame
            )
        return result

    def _score(self, result: ComparedBag, bag: BagData, lab3: dict) -> None:
        reference = window(result.trajectories[REFERENCE], result.eval_start)
        methods = {n: t for n, t in result.trajectories.items() if n != REFERENCE}
        result.errors = {n: errors_against(t, reference, self._max_gap) for n, t in methods.items()}
        result.lab3_errors = self._lab3_errors(lab3)
        result.crosschecks = self._crosschecks(result, lab3)
        result.range_stats = self._range_stats(result, bag)
        probability = self._ekf_configs[0].gate.consistency_probability
        result.consistency = [
            consistency_stats(run, result.first_stamp, probability) for run in result.runs.values()
        ]
        beacon = next(t for t in lab3.values() if t.frame == "global" and t.name != REFERENCE)
        odom = lab3[self._comparison.evaluation.crosscheck_odometry]
        result.gaps = measurement_gaps(beacon, odom, self._comparison.evaluation.min_gap)

    def _lab3_errors(self, lab3: dict) -> dict:
        """Exactly the lab 3 table: whole run, odometry with the whole-run fit."""
        reference = lab3[REFERENCE]
        errors = {}
        for name, traj in lab3.items():
            if name == REFERENCE:
                continue
            aligned = (
                align_to(traj, reference, self._max_gap) if traj.frame == ODOMETRY_FRAME else traj
            )
            errors[name] = errors_against(aligned, reference, self._max_gap)
        return errors

    def _crosschecks(self, result: ComparedBag, lab3: dict) -> list:
        """All methods sampled at the same times (new tag_pose samples), so counts match."""
        evaluation = self._comparison.evaluation
        odom = lab3[evaluation.crosscheck_odometry]
        times = window(result.trajectories[REFERENCE], result.eval_start).t
        uwb_based = [t for t in result.trajectories.values() if t.frame == "global"]
        return [crosscheck(resample(t, times, self._max_gap), odom, evaluation) for t in uwb_based]

    def _range_stats(self, result: ComparedBag, bag: BagData) -> list:
        sets = new_range_sets(bag, result.eval_start)
        height = self._ekf_configs[0].localization.tag_height
        return [
            range_prediction_stats(name, range_residuals(traj, sets, height))
            for name, traj in result.trajectories.items()
        ]


def _anchors(bag: BagData) -> list:
    seen = {a.anchor_id: (a.anchor_id, a.x, a.y) for m in bag.tag_status for a in m.anchors}
    return sorted(seen.values())
