# Lab 3 code and results we build on (`mobrob-l3-decawave/code/`)

Lab 3 (`/home/lemonx/it/pwr/mobile_robotics/mobrob-l3-decawave/`) already
has all inputs of the EKF: bag reading, message decoding, odometry,
trilateration and evaluation. This page lists what exists there as of
2026-12-02. `beacon_localization` and `decawave_msgs` are copied unchanged
into this repo's `code/` (Q8).

## ROS 2 packages (colcon workspace `code/`, tested on Jazzy)

| Package | Content |
|---|---|
| `beacon_localization` | core library (plain Python, runs without ROS) + node `beacon_node` |
| `beacon_live_plot` | node `live_plot`, live matplotlib view |
| `decawave_msgs` | reconstructed message definitions, needed for `ros2 bag play` |
| `pioneer_odom` | original lab 2 odometry node |

## Modules of `beacon_localization` useful for the EKF

| File | What it gives |
|---|---|
| `config.py` | dataclasses `LocalizationConfig`, `OdometryConfig`, `EvaluationConfig`, `AppConfig` |
| `cdr.py`, `messages.py` | decode raw CDR bytes into dataclasses (`WheelState`, anchor arrays, `Tag`, odometry) |
| `bag_reader.py` | `read_bag(path) -> BagData` with `sqlite3`, no ROS needed |
| `beacon_localizer.py` | skips repeated range sets, calls the solver |
| `trilateration.py` | `Trilaterator.solve(stamp, anchors, ranges) -> Fix`: linear LS + `scipy.optimize.least_squares` |
| `odometry.py` | `EncoderOdometry(cfg, scale)`, `VelocityOdometry(cfg)`, `wrap_angle` |
| `trajectories.py` | `Trajectory(name, t, xy, frame)` and builders for every method |
| `evaluation.py` | `sample_at`, `rigid_transform_2d`, `align_to`, `errors_against`, `error_stats`, `static_spread` |
| `crosscheck.py` | second reference (calibrated odometry): lag search and gap table |
| `plots.py`, `analyze.py` | figures, `results.md`, CLI |
| `node.py` | ROS 2 node, subscribes with `raw=True` |

## Odometry model and parameters

Differential drive, midpoint integration:
`ds = (ds_L + ds_R)/2`, `dθ = (ds_R − ds_L)/b`,
`x += ds·cos(θ + dθ/2)`, `y += ds·sin(θ + dθ/2)`.

| Parameter | Value |
|---|---|
| `wheel_base` b | 0.325 m |
| `wheel_radius` (measured) | 0.0975 m |
| effective radius (lab 2 calibration ×1/1.0245) | ≈ 0.0952 m |
| ticks per wheel rad | 4 · 500 · 38.3 / 2π |
| `joint_states.velocity` | linear wheel speed, mm/s |

Loop closure |end − start| [m], lab 3, 2026-11-25:

| Bag | robot odom | ticks | ticks calibrated | velocity |
|---|---|---|---|---|
| `loc_5m_ret` | 0.340 | 0.432 | 0.054 | 0.068 |
| `loc_square_left` | 0.032 | 0.200 | 0.077 | 0.074 |
| `loc_square_right` | 0.052 | 0.121 | 0.005 | 0.017 |

## Evaluation framework

- Reference: `tag_pose` (repeats dropped). No ground truth exists.
- Time matching: linear interpolation at reference times if neighbours are
  ≤ 0.3 s apart (`max_sync_gap`).
- Odometry is mapped to the global frame by a best-fit rigid 2D transform
  over the whole run (Kabsch). This is optimistic for odometry.
- Metrics: mean, RMSE, median, p95, max distance; static spread; closure.
- Cross-check: calibrated tick odometry as a second reference, with a
  ±1 s lag search. It showed that `tag_pose` lags by 0.2–0.5 s.

## Results to beat (RMSE to `tag_pose` [m], lab 3, 2026-11-25)

| Bag | beacon LS | odom (robot) | odom (ticks calibrated) |
|---|---|---|---|
| `loc_5m_ret` | 0.278 | 0.217 | 0.188 |
| `loc_square_left` | 0.315 | 0.242 | 0.229 |
| `loc_square_right` | 0.200 | 0.154 | 0.142 |

Cross-check max distance to calibrated odometry: `tag_pose` 0.58–1.01 m,
beacon LS 0.29–0.49 m.

## Known limitations (as of 2026-12-02)
- Odometry looks best only because of the whole-run alignment, which an
  online filter does not get. The EKF must be compared fairly (see
  [proposal 0001](../proposals/0001-ekf-localization.md#evaluation-t2)).
- Beacon LS has no temporal filtering, so it is noisier than `tag_pose`.
