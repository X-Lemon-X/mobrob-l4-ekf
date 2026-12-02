# Code

Three ROS 2 packages (colcon workspace = this folder):

- `ekf_localization/`: **lab 4**. The EKF (simple and baseline variants), its
  comparison with all other methods, the noise sweep, the ROS 2 node, and the tests.
  The core is plain Python and runs without ROS.
- `beacon_localization/`: copied unchanged from lab 3 (`mobrob-l3-decawave`).
  Bag reading, message decoding, lab 2 odometry, trilateration and the lab 3
  evaluation. The EKF imports it.
- `decawave_msgs/`: message definitions reconstructed in lab 3. Needed for
  `ros2 bag play` and for the node when the original package is missing.
  **Do not build it on a lab robot that already has its own `decawave_msgs`.**

The bags are in [`../data/`](../data/README.md). Everything below runs from this folder.

## 1. Offline comparison (no ROS needed)

Python 3.12 with numpy, scipy and matplotlib.

```bash
export PYTHONPATH=beacon_localization:ekf_localization
python3 -m ekf_localization.analyze ../data/loc_5m_ret ../data/loc_square_left \
    ../data/loc_square_right --out ../report/results
# options: --range-sigma 0.15 --position-sigma 0.15 --wheel-noise 0.02 --tag-height 0.3
```

This writes `results.md` and three figures per bag: `<bag>_xy.png`,
`<bag>_error.png` and `<bag>_filter.png`.

Noise sweep (both variants, 16 parameter pairs each, about 30 s):

```bash
python3 -m ekf_localization.sweep ../data/loc_* --out ../report/results/sweep.md
```

## 2. Tests

From the repository root (pytest finds the paths in `pyproject.toml`):

```bash
python3 -m pytest
```

The tests cover:
- Jacobians against finite differences, and the worked example of `prep/README.md`.
- The gates, the initializer, repeat skipping, and wheel-speed timing.
- A simulated run with ground truth: the EKF must beat both trilateration and
  odometry, and NIS ≈ 1 when the noise is set right.
- On the real bags: the lab 3 numbers are reproduced exactly.

Formatting and lint: `ruff format --check code/ekf_localization && ruff check code/ekf_localization`
(config in `pyproject.toml`, pre-commit hook in `.pre-commit-config.yaml`).

## 3. ROS 2 (tested on Jazzy, 2026-12-02)

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install      # on a robot with its own decawave_msgs:
                                    #   add --packages-skip decawave_msgs
source install/setup.bash

# terminal 1
ros2 run ekf_localization ekf_node --ros-args -p robot:=pioneer4 -p mode:=ranges \
    -p output_dir:=results_live
# terminal 2 (same sourcing)
ros2 bag play ../data/loc_square_right
```

Parameters: `robot`, `mode` (`ranges` = baseline, `tag_pose` = simple),
`range_sigma`, `position_sigma`, `wheel_noise`, `tag_height`, `output_dir`.

The node:
- publishes `/<robot>/ekf_pose` (`geometry_msgs/PoseWithCovarianceStamped`,
  frame `map`) once the filter is initialized, which happens after ≥ 1 m of driving;
- logs each update (NIS, ranges used and rejected);
- on Ctrl+C, runs the offline comparison (both variants) on everything it
  received, and writes it to `output_dir`.

### Live plot (matplotlib)

A separate node that computes everything itself: both EKFs, the lab 3
trilateration, `tag_pose`, and all odometries (robot `/odom`, and ours from
ticks, calibrated ticks and wheel velocities). It does not need `ekf_node`,
but both can run together.

```bash
# terminal 1
ros2 run ekf_localization live_plot --ros-args -p robot:=pioneer4
# terminal 2
ros2 bag play ../data/loc_square_right          # slower: add -r 0.5
```

The window has three panels:
- **Left:** map with the anchors and all paths, plus the current 2σ ellipse
  and heading arrow of each EKF. Odometry appears once the baseline EKF
  starts: it is aligned once to the trilateration fixes received until then
  (the "start fit"), then frozen, so its drift stays visible.
- **Top right:** distance to `tag_pose` over time.
- **Bottom right:** σxy (solid) and σθ (dotted) of both EKFs.

The title line shows the baseline pose, σ and the last update. The EKFs
appear after about 1 m of driving (initialization). Close the window or press
Ctrl+C to stop; `-p snapshot_file:=view.png` saves the last view.

Restart the node before playing another bag, and don't use `ros2 bag play
--loop`. The filter ignores messages older than its current time, so it
would stop after the jump back.

## Module map (`ekf_localization/ekf_localization/`)

| File | Role |
|---|---|
| `config.py` | all parameters (dataclasses); `ObservationMode` selects the variant |
| `motion_model.py` | differential drive `f`, Jacobians `F`, `V`, wheel noise `M` |
| `observation_models.py` | range model (baseline) and position model (simple) with `H` |
| `gating.py` | chi-square gates: per range, or joint for (x, y) |
| `kalman_filter.py` | predict, gated update in Joseph form, NIS |
| `initializer.py` | initial pose and heading from a rigid fit of dead reckoning to UWB |
| `measurement_sources.py` | one strategy per variant: topic, repeat skipping, observation |
| `localizer.py` | online filter: holds wheel speeds, predicts to each measurement time |
| `bag_runner.py` | runs the localizer over a bag in time order and records the results |
| `comparison.py` | every method on one bag: alignment, errors, cross-check, consistency |
| `range_prediction.py` | ground-truth-free metric: residual of the next, not yet used, range set |
| `consistency.py`, `trajectory_tools.py` | NIS statistics; window, resample and align helpers |
| `report.py`, `plots.py`, `styles.py` | markdown tables and figures |
| `analyze.py`, `sweep.py`, `settings.py` | command-line tools |
| `node.py` | ROS 2 node `ekf_node` |
| `live_tracker.py`, `live_odometry.py`, `live_view.py`, `live_plot.py` | live view: logic without ROS (filters, odometries), matplotlib window, ROS 2 node `live_plot` |
