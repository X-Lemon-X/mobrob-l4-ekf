# EKF implementation (`code/ekf_localization/`)

How the filter is built, as of 2026-12-02. The equations are in
[prep/README.md](../../prep/README.md), and commands are in
[code/README.md](../../code/README.md). Results:
[ekf-results.md](ekf-results.md).

## Variants
- `ObservationMode.RANGES` (baseline, variant 2): ranges from `tag_status`.
  Each anchor is one component, gated alone with χ²(1) at p = 0.99.
- `ObservationMode.TAG_POSE` (simple, variant 1): `tag_pose` (x, y) with
  `H = [I 0]`, gated jointly with χ²(2) at p = 0.99.
- Variant 3 (`cmd_vel`) is not implemented (no data, Q13).

Both share `DiffDriveMotionModel`, `ExtendedKalmanFilter` and
`PoseInitializer`. A variant is a `MeasurementSource` strategy
(`measurement_sources.py`).

## Control input and timing
- `joint_states.velocity` (mm/s, × `velocity_to_mps`). Each value is held
  until the next `joint_states` message (zero-order hold), because the ticks
  between messages k−1 and k match `velocity[k−1]·Δt` to 0.2–0.3 mm. Using
  `velocity[k]` instead gives 1.8–2.8 mm per step (measured 2026-12-02 on
  all three bags).
- Before each update the filter predicts exactly to the measurement stamp.
- Events are merged by header stamp. On equal stamps, wheels are applied
  before measurements. Header stamps of all four topics are monotonic and
  on one clock.
- Repeated measurements are skipped by content: `measurement_key` for
  ranges, (x, y, z) for `tag_pose`. A repeat of the old range set gets a
  new header stamp.

## Initialization
- Before initialization the localizer dead-reckons in its own frame.
- Every UWB position is stored with the dead-reckoned position at the same
  time. For ranges the position is the lab 3 `Trilaterator` fix; for the
  simple variant it is `tag_pose`.
- The filter starts once there are ≥ 5 positions spanning ≥ 1 m of
  driving (`InitConfig`). `rigid_transform_2d` fits rotation and
  translation; the rotation gives the heading.
- Initial σ: position = fit residual (floor 0.1 m); heading =
  residual / √Σ|q_i − q̄|² (floor 0.05 rad).
- Measured: initialization after 12.0 s, 7.4 s and 6.0 s
  (`loc_5m_ret`, `square_left`, `square_right`).

## Parameters (`config.py`), chosen 2026-12-02
| Parameter | Value | Why |
|---|---|---|
| `range_sigma` | 0.15 m | baseline NIS/dim = 1.03 (sweep mean over 3 bags) |
| `position_sigma` | 0.15 m | not tuned by NIS: `tag_pose` errors are time-correlated, see [ekf-results.md](ekf-results.md#noise-sweep) |
| `wheel_noise` k | 0.02 m^½ | NIS barely depends on k; lab 2 loop closures of 0.5–8 cm over 5–10 m support it |
| `tag_height` | 0.3 m | lab 3 default (Q1) |
| gate probability | 0.99 | χ²(1) = 6.63, χ²(2) = 9.21 |

## Consistency metric
- `nis_per_dimension` = Σ NIS of the *accepted* components / number
  accepted.
- `inside_bound` = share of updates whose full (pre-gate) NIS is below
  χ²_n(0.95).
- Including rejected outliers in the mean was wrong. In the simulation, five
  rejected +2 m outliers raised NIS/dim from 0.46 to 1.41 (found and fixed
  2026-12-02).

## Tests (`code/ekf_localization/test/`, 44 tests, pytest)
- Jacobians against finite differences; the prep worked example to 6e-6.
- Gates; the initializer on exact and noisy data; wheel-speed timing.
- A simulated square run (2 laps, 2 % wheel scale error, 0.1 m range noise,
  a 5 s gap, +2 m outliers). Measured against truth: EKF RMSE 0.038 m,
  trilateration 0.124 m, start-aligned odometry 0.516 m. With
  `range_sigma` = true noise, NIS/dim = 0.94.
- On the real bags: the lab 3 RMSE values are reproduced to 5e-4 m.
- The ROS 2 node was tested with `ros2 bag play loc_square_right` on Jazzy
  (2026-12-02). It gave the same 140 updates and the same RMSE (0.158 m) as
  the offline run.

## Live plot (`live_plot` node)
- `LiveTracker` runs both EKFs and the lab 3 `BeaconLocalizer` on decoded
  messages, without ROS or matplotlib (tested in `test_live.py`).
- `LiveOdometries` runs the three lab 2 odometries and records robot
  `/odom`. When the baseline EKF starts it aligns each one once, with
  `start_transform`, to the trilateration fixes received so far. This is
  the same start fit as offline, and the transform then stays frozen.
  `LiveView` draws them, and `live_plot.py` connects ROS to the view: the
  executor runs in a background thread, the window in the main thread.
- Tested 2026-12-02 with `ros2 bag play loc_square_right` on Jazzy. Ctrl+C
  stops it cleanly and `snapshot_file` writes the last view.
- Old stamps are ignored, so after `ros2 bag play --loop` jumps back in time
  the filter stops predicting. Restart the node for each bag.

## Known limitations (as of 2026-12-02)
- Tag height (Q1) and offset from the axle (Q3) are assumed (0.3 m, 0 m).
- No ground truth on the bags; see the metrics in [ekf-results.md](ekf-results.md).
- Anchors `0FB6` and `51B8` range biases (−0.13 to −0.19 m in two bags)
  are not modelled.
- The filter has no output before initialization (the first 6–12 s of
  each bag).
