# Report – Lab 4: EKF localization

### Authors

- Patryk Dudziński
- Jakub Staudt

We fuse wheel odometry (lab 2) with Decawave UWB ranging (lab 3) in an
Extended Kalman Filter. Two T1 variants are implemented and compared (T3):

- **baseline** (variant 2): wheel velocities from `/joint_states` for the
  prediction and UWB ranges from `/tag_status` for the correction;
- **simple** (variant 1): the same prediction, with the built-in position
  `/tag_pose` as the observation.

## 1. Data

Three ROS 2 bags of robot `pioneer4` (`loc_5m_ret`, `loc_square_left`,
`loc_square_right`). The global frame is the frame of the anchor
coordinates in `tag_status` (anchor `1419` at the origin, all four anchors
at z = 1.6 m). Units are metres, seconds and radians.

Properties of the data that shaped the filter:

- All topics are published at 10 Hz. `tag_status` and `tag_pose` repeat old
  values until a new measurement arrives, and a repeat gets a new header
  stamp. The real UWB rate is 1.2–6.1 Hz, with gaps of 1–10 s.
- `joint_states.velocity` is the linear wheel speed in mm/s. The encoder
  distance between messages k−1 and k matches `velocity[k−1]·Δt` to
  0.2–0.3 mm per step, but `velocity[k]·Δt` only to 1.8–2.8 mm. Each
  velocity therefore applies to the interval *after* its message.
- **No sensor provides a covariance.** `/odom` has all-zero covariance
  matrices (ROS convention for "unknown"), `JointState` has no such field,
  the anchor quality fields are always 1.0, and `tag_pose.quality` is 0.0 in
  17–29 % of messages even for good positions. All covariances below were
  therefore estimated from the data (section 2.5).

## 2. EKF algorithm

### 2.1 State

$$
\mathbf{x} = \begin{bmatrix} x & y & \theta \end{bmatrix}^T, \qquad
\mathbf{P} = \operatorname{cov}(\mathbf{x})
$$

$(x, y)$ is the wheel-axle midpoint in the global frame and $\theta$ the
heading. The tag height is fixed at $h = 0.3$ m: all anchors are at the
same height, so the height is almost unobservable.

### 2.2 Motion model (both variants)

The control input is the distance travelled by each wheel since the last
step, with the speed held from the previous `joint_states` message:

$$
\mathbf{u} = \begin{bmatrix} \Delta s_L \\ \Delta s_R \end{bmatrix}
= \Delta t \begin{bmatrix} v_L \\ v_R \end{bmatrix}, \qquad
\Delta s = \frac{\Delta s_L + \Delta s_R}{2}, \qquad
\Delta\theta = \frac{\Delta s_R - \Delta s_L}{b}, \qquad b = 0.325 \text{ m}
$$

Differential drive with midpoint integration, $\varphi = \theta + \Delta\theta/2$:

$$
\mathbf{x}_k = f(\mathbf{x}_{k-1}, \mathbf{u}_k) =
\begin{bmatrix}
x + \Delta s \cos\varphi \\
y + \Delta s \sin\varphi \\
\theta + \Delta\theta
\end{bmatrix}
$$

Jacobians with respect to the state and to the wheel distances:

$$
\mathbf{F} = \frac{\partial f}{\partial \mathbf{x}} =
\begin{bmatrix}
1 & 0 & -\Delta s \sin\varphi \\
0 & 1 & \Delta s \cos\varphi \\
0 & 0 & 1
\end{bmatrix},
\qquad
\mathbf{V} = \frac{\partial f}{\partial \mathbf{u}} =
\begin{bmatrix}
\frac{1}{2}\cos\varphi + \frac{\Delta s}{2b}\sin\varphi &
\frac{1}{2}\cos\varphi - \frac{\Delta s}{2b}\sin\varphi \\[3pt]
\frac{1}{2}\sin\varphi - \frac{\Delta s}{2b}\cos\varphi &
\frac{1}{2}\sin\varphi + \frac{\Delta s}{2b}\cos\varphi \\[3pt]
-\frac{1}{b} & \frac{1}{b}
\end{bmatrix}
$$

Wheel noise grows with the distance travelled, and is zero when the
wheels do not turn:

$$
\mathbf{M} = \operatorname{diag}\left(k^2|\Delta s_L|,\; k^2|\Delta s_R|\right),
\qquad \mathbf{Q} = \mathbf{V}\mathbf{M}\mathbf{V}^T
$$

### 2.3 Observation models

**Baseline: ranges.** For anchor $i$ at $(x_i, y_i, z_i)$:

$$
h_i(\mathbf{x}) = \sqrt{(x - x_i)^2 + (y - y_i)^2 + (h - z_i)^2},
\qquad
\mathbf{H}_i = \begin{bmatrix} \dfrac{x - x_i}{h_i} & \dfrac{y - y_i}{h_i} & 0 \end{bmatrix},
\qquad R_i = \sigma_r^2
$$

The 3–4 ranges of one message are stacked into one update. A range does
not depend on the heading, so $\theta$ is corrected only through the
$x$–$\theta$ and $y$–$\theta$ covariance that $\mathbf{F}$ builds up while
the robot drives.

**Simple: `tag_pose`.**

$$
\mathbf{z} = \begin{bmatrix} x_\text{tag} \\ y_\text{tag} \end{bmatrix},
\qquad
\mathbf{H} = \begin{bmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \end{bmatrix},
\qquad
\mathbf{R} = \sigma_p^2 \mathbf{I}_2
$$

### 2.4 Filter steps

Prediction, at every `joint_states` message and before every update
(predicted exactly to the measurement time):

$$
\hat{\mathbf{x}}^- = f(\hat{\mathbf{x}}, \mathbf{u}), \qquad
\mathbf{P}^- = \mathbf{F}\mathbf{P}\mathbf{F}^T + \mathbf{V}\mathbf{M}\mathbf{V}^T
$$

Correction, at every *new* measurement (repeats are skipped by content):

$$
\boldsymbol{\nu} = \mathbf{z} - h(\hat{\mathbf{x}}^-), \quad
\mathbf{S} = \mathbf{H}\mathbf{P}^-\mathbf{H}^T + \mathbf{R}, \quad
\mathbf{K} = \mathbf{P}^-\mathbf{H}^T\mathbf{S}^{-1}, \quad
\hat{\mathbf{x}} = \hat{\mathbf{x}}^- + \mathbf{K}\boldsymbol{\nu}
$$

$$
\mathbf{P} = (\mathbf{I}-\mathbf{K}\mathbf{H})\mathbf{P}^-(\mathbf{I}-\mathbf{K}\mathbf{H})^T + \mathbf{K}\mathbf{R}\mathbf{K}^T
\quad \text{(Joseph form)}
$$

**Outlier gate.** A measurement is rejected if its normalized innovation
squared exceeds the 99 % $\chi^2$ quantile. For ranges each component is
tested alone, $\nu_i^2/S_{ii} > 6.63$; for `tag_pose` the 2D vector is
tested jointly, $\boldsymbol{\nu}^T\mathbf{S}^{-1}\boldsymbol{\nu} > 9.21$.

**Initialization.** No sensor measures the heading in the global frame,
and the robot stands still for the first 3–6 s of every bag. Until the
filter starts, the robot is dead-reckoned in its own frame. Each UWB
position (lab 3 trilateration for the baseline, `tag_pose` for the simple
variant) is stored with the dead-reckoned position at the same time. After
≥ 5 positions spanning ≥ 1 m of driving, a rigid 2D transform (rotation +
translation, Kabsch) maps the dead-reckoned path onto the UWB positions.
The rotation gives the heading, and the fit residual $s$ gives the initial
uncertainty:
$\sigma_{xy} = \max(s, 0.1\text{ m})$,
$\sigma_\theta = \max\left(s/\sqrt{\sum_i\|\mathbf{q}_i - \bar{\mathbf{q}}\|^2},\; 0.05\text{ rad}\right)$,
where $\mathbf{q}_i$ are the dead-reckoned positions.

### 2.5 Covariances

| Parameter | Value | How it was determined |
|---|---|---|
| $\sigma_r$ (range) | 0.15 m | residuals of the ranges against the lab 3 fix: std 0.05–0.13 m per anchor, ≈ 1.4× more after correcting for the 2 fitted parameters; confirmed by the NIS (below) |
| $\sigma_p$ (`tag_pose`) | 0.15 m | static spread is only 0.002–0.06 m, but while moving `tag_pose` lags and jumps; equal to $\sigma_r$ for a fair comparison |
| $k$ (wheels) | 0.02 m$^{1/2}$ | 2 cm per wheel after 1 m; the calibrated lab 2 odometry closes the loops in these bags to 0.5–8 cm over 5–10 m |

The values were checked with a sweep over $\sigma \in \{0.10, 0.15, 0.20, 0.30\}$ m
and $k \in \{0.01, 0.02, 0.05, 0.10\}$ m$^{1/2}$, with one parameter set for
all three bags ([`results/sweep.md`](results/sweep.md)). For a consistent
filter the mean NIS per measurement component is 1. For the baseline it is
1.29–1.42 at $\sigma_r = 0.10$ m (13–17 % of the ranges are rejected),
**1.02–1.07 at $\sigma_r = 0.15$ m**, and 0.62–0.69 at $\sigma_r = 0.20$ m.
The NIS hardly depends on $k$, and the RMSE to `tag_pose` stays between
0.200 and 0.234 m over the whole grid, so the result does not hinge on
fine tuning. NIS cannot be used to tune $\sigma_p$: `tag_pose` is already
filtered inside the tag, so its errors are correlated in time, and the NIS
per component stays at 0.14–0.68 for every pair.

## 3. Implementation

Package `code/ekf_localization` (Python, ROS 2 Jazzy). It reuses bag
reading, message decoding, the lab 2 odometry and the lab 3 trilateration
and evaluation (copied unchanged). The filter core runs without ROS, so the
same code serves:

- `analyze` / `sweep`: offline comparison of all methods on the bags;
- `ekf_node`: online filter, publishes `/<robot>/ekf_pose`
  (`PoseWithCovarianceStamped`);
- `live_plot`: live view of both EKFs, trilateration, `tag_pose` and all
  odometries (figure 4).

45 unit tests check:
- the Jacobians against finite differences;
- a hand-computed predict/update example;
- the gates, the initializer and the wheel-speed timing;
- the reproduction of the lab 3 numbers;
- a simulated run with ground truth (2 % wheel scale error, 0.1 m range
  noise, a 5 s gap, +2 m outliers). There the baseline EKF reaches
  0.038 m RMSE against the truth, trilateration 0.124 m, and odometry
  aligned on the start 0.516 m. With $\sigma_r$ equal to the simulated
  noise, the NIS per component is 0.94.

## 4. Evaluation method (T2)

There is no ground truth, so we use three measures with different errors:

1. **Distance to `tag_pose`.** It is a reference, not the truth: lab 3
   showed it lags the robot by 0.2–0.5 s and jumps by up to 1 m after gaps.
   The simple EKF is corrected by `tag_pose` itself, so its score here is
   partly circular.
2. **Max distance to the calibrated wheel odometry**, after a rigid
   alignment, with a ±1 s lag search (lab 3 cross-check). Odometry is
   smooth and has no lag. The EKFs use wheel velocities themselves, so a
   small value shows the absence of jumps and lag, not accuracy.
3. **Prediction of the next range set.** For every new range set, each
   method's last position *before* the set arrived predicts the ranges, and
   we report the RMSE of $r_i - \|\mathbf{p} - \mathbf{a}_i\|$. No method
   has used the ranges it is scored on. The floor is the range noise plus
   anchor biases (≈ 0.15 m).

Fairness rules:
- All methods are scored on the same interval, from EKF initialization on
  (12.0, 7.4 and 6.0 s after the start).
- The EKFs and trilateration need no alignment.
- Odometry has its own frame. It is aligned in two ways:
  - **start fit:** fitted only to the trilateration fixes before EKF
    initialization, i.e. the information an online method has;
  - **whole-run fit:** fitted to `tag_pose` over the whole run, as in lab 3.
    This is optimistic, because it hides the drift and uses the reference
    itself.

## 5. Results

### 5.1 Comparison of all methods

RMSE to `tag_pose` [m]:

| Method | `loc_5m_ret` | `loc_square_left` | `loc_square_right` |
|---|---|---|---|
| **EKF baseline (ranges)** | **0.239** | 0.264 | **0.158** |
| EKF simple (`tag_pose`)* | 0.152 | 0.253 | 0.119 |
| trilateration (lab 3) | 0.257 | 0.322 | 0.179 |
| odom robot, start fit | 0.253 | 0.256 | 0.293 |
| odom ours ticks, start fit | 0.292 | 0.248 | 0.296 |
| odom ours ticks calibrated, start fit | 0.254 | **0.247** | 0.290 |
| odom ours velocity, start fit | 0.248 | 0.252 | 0.283 |
| odom ours ticks calibrated, whole-run fit† | 0.164 | 0.249 | 0.126 |

\* corrected by `tag_pose` itself. † optimistic: aligned to `tag_pose` over
the whole run.

Max distance to the calibrated wheel odometry [m] / best lag [s]
(lag > 0: the method is behind the odometry):

| Method | `loc_5m_ret` | `loc_square_left` | `loc_square_right` |
|---|---|---|---|
| **EKF baseline (ranges)** | **0.190** / −0.20 | 0.083 / −0.15 | **0.171** / 0.00 |
| EKF simple (`tag_pose`) | 0.368 / +0.15 | **0.076** / +0.20 | 0.203 / +0.05 |
| `tag_pose` (built-in) | 0.505 / +0.20 | 0.821 / +0.50 | 0.330 / +0.25 |
| trilateration (lab 3) | 0.491 / −0.25 | 0.283 / −0.95 | 0.425 / −0.10 |

RMSE of the next-range-set prediction [m]:

| Method | `loc_5m_ret` | `loc_square_left` | `loc_square_right` |
|---|---|---|---|
| **EKF baseline (ranges)** | **0.176** | 0.160 | **0.173** |
| EKF simple (`tag_pose`) | 0.237 | **0.159** | 0.187 |
| `tag_pose` (built-in) | 0.235 | 0.238 | 0.195 |
| trilateration (lab 3) | 0.182 | 0.305 | 0.177 |
| odom ours ticks calibrated, start fit | 0.222 | 0.183 | 0.256 |
| odom ours velocity, start fit | 0.202 | 0.171 | 0.248 |
| odom ours velocity, whole-run fit† | 0.198 | 0.163 | 0.182 |

All variants of the odometry and further statistics (mean, median, p95, max)
are in [`results/results.md`](results/results.md).

![loc_5m_ret trajectories](results/loc_5m_ret_xy.png)

*Figure 1. `loc_5m_ret`: trajectories in the global frame. Magenta ellipses:
2σ position uncertainty of the baseline EKF every 1 m; circle: EKF
initialization.*

![loc_square_right trajectories](results/loc_square_right_xy.png)

*Figure 2. `loc_square_right`. The start-aligned odometry (dash-dot) is
rotated against the UWB methods: a heading error at the start is never
corrected without UWB. The baseline EKF follows the square without the
trilateration spikes.*

![loc_square_right errors](results/loc_square_right_error.png)

*Figure 3a. `loc_square_right`: distance to `tag_pose` over time. Grey:
intervals without a new range set.*

![loc_5m_ret filter state](results/loc_5m_ret_filter.png)

*Figure 3b. `loc_5m_ret`: top, standard deviation of the position (solid)
and heading (dotted); bottom, NIS per component for each update with the
95 % bound. The uncertainty grows in every gap (grey) and drops at the next
update.*

![live view](figures/live_view_5m_ret.png)

*Figure 4. Live view (`live_plot` node) at the end of `ros2 bag play
loc_5m_ret`: all methods, odometries aligned when the baseline EKF starts.*

Figures for `loc_square_left` and the remaining plots:
[`results/`](results/results.md).

### 5.2 Filter consistency

| Bag | Filter | updates | rejected components | NIS / component | updates inside 95 % bound |
|---|---|---|---|---|---|
| `loc_5m_ret` | baseline | 196 | 14 / 779 | 1.14 | 92.3 % |
| `loc_square_left` | baseline | 22 | 2 / 88 | 0.82 | 90.9 % |
| `loc_square_right` | baseline | 140 | 13 / 554 | 1.12 | 91.4 % |
| `loc_5m_ret` | simple | 196 | 2 / 392 | 0.50 | 98.5 % |
| `loc_square_left` | simple | 22 | 4 / 44 | 0.18 | 90.9 % |
| `loc_square_right` | simple | 139 | 0 / 278 | 0.33 | 100 % |

The mean NIS is computed over the accepted components only. The share
inside the bound uses the full NIS of each update before gating. The
baseline is close to consistent. About 91–92 % of its updates lie inside
the 95 % bound instead of 95 %. The likely cause is per-anchor range
biases: anchors `0FB6` and `51B8` read 0.13–0.19 m short in two of the
bags, which a white-noise model does not cover.

### 5.3 Simple vs baseline (T3)

Both variants use the same prediction, parameters and gate; only the
observation differs.

- The baseline is better at predicting the next ranges in 2 of 3 bags and
  equal in the third (0.160 vs 0.159 m).
- The simple variant inherits the lag of `tag_pose`: +0.05 to +0.20 s
  against odometry, against −0.20 to 0.00 s for the baseline.
- The simple variant also inherits the jumps of `tag_pose`: its max
  distance to odometry in `loc_5m_ret` is 0.368 m, against 0.190 m for the
  baseline.
- Its lower RMSE to `tag_pose` is expected, because it is pulled towards
  `tag_pose` at every update.

The baseline also has practical advantages:
- it can use a set with only 2–3 good ranges;
- it rejects a single bad range instead of a whole position;
- it does not depend on the unknown filter inside the tag.

The noise sweep in section 2.5 is the second T3 comparison: the
measurement and process noise change the consistency strongly, but the
accuracy only slightly.

## 6. Conclusions

- **The baseline EKF is better than trilateration on every bag:** its
  RMSE to `tag_pose` is 7 %, 18 % and 12 % lower, and its max distance to
  odometry is 2.5–3.4× lower. It has no lag (≤ 0.2 s) and no 0.5–1 m jumps
  after measurement gaps. It predicts the next range set best, or equal
  best, in all bags.
- **Against odometry with only the information available online (start
  fit), the EKF is better on 2 of 3 bags.** In `loc_square_left` it is
  0.017 m worse in RMSE to `tag_pose`, but still better in next-range
  prediction (0.160 vs 0.183 m). That bag has only 22 UWB updates after
  initialization and two 10 s gaps. Odometry looks better only with the
  whole-run fit to `tag_pose`, which no online method has.
- **Fusion fixes the weakness of each sensor.** Odometry carries the
  estimate through UWB gaps of up to 10 s, during which the uncertainty
  grows. UWB removes the odometry drift and the heading error, which would
  otherwise never be corrected (figure 2).
- **Raw ranges are the better observation than `tag_pose`:** the simple
  variant inherits the lag and jumps of the tag's internal filter.
- **No sensor provides covariances.** $\sigma_r = 0.15$ m and
  $k = 0.02$ m$^{1/2}$ were estimated from the data and confirmed by the
  NIS (1.03 averaged over the bags).

Limitations:
- There is no ground truth on the bags; all three measures are proxies.
- The tag height (0.3 m) and the tag offset from the axle (0) are assumed,
  not measured.
- The anchor range biases are not modelled.
- The filter gives no output until the robot has driven about 1 m (the
  first 6–12 s of each bag).
- The harder variant (`/cmd_vel`) needs a recording that contains that
  topic.

## How to reproduce

```bash
cd code
export PYTHONPATH=beacon_localization:ekf_localization
python3 -m ekf_localization.analyze ../data/loc_5m_ret ../data/loc_square_left \
    ../data/loc_square_right --out ../report/results
python3 -m ekf_localization.sweep ../data/loc_* --out ../report/results/sweep.md
cd .. && python3 -m pytest      # 45 tests
```

The bags go into `data/`, downloaded from the
[lab index](https://kcir.pwr.edu.pl/~jjakubia/l15/lab_localization/).
ROS 2 nodes (`ekf_node`, `live_plot`): [`code/README.md`](../code/README.md).
