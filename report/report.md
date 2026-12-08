# Report – Lab 4: EKF localization

**Authors:** Patryk Dudziński, Jakub Staudt

We fuse wheel odometry (lab 2) with Decawave UWB ranging (lab 3) in an Extended Kalman Filter. Two T1 variants are compared (T3):

| Variant | Prediction | Correction |
|:--|:--|:--|
| **baseline** | wheel velocities, `/joint_states` | UWB ranges, `/tag_status` |
| **simple** | wheel velocities, `/joint_states` | position, `/tag_pose` |

## 1. Data

Three bags of `pioneer4`: `5m_ret`, `square_left`, `square_right` (prefix `loc_`). The global frame is that of the four anchors (all at z = 1.6 m). All topics run at 10 Hz, but UWB repeats old values: new range sets arrive at only 1.2–6.1 Hz, with gaps of up to 10 s. Repeats are skipped by content. Each wheel velocity applies to the interval *after* its message (it matches the encoders to 0.2–0.3 mm per step, against 1.8–2.8 mm otherwise). No sensor provides a usable covariance.

## 2. EKF

### 2.1 Motion model

**State** $\mathbf{x} = [x, y, \theta]^T$ (wheel-axle midpoint and heading). **Input** $\mathbf{u} = [\Delta s_L, \Delta s_R]^T = \Delta t\,[v_L, v_R]^T$. With $\Delta s = (\Delta s_L+\Delta s_R)/2$, $\Delta\theta = (\Delta s_R-\Delta s_L)/b$, $b = 0.325$ m, $\varphi = \theta+\Delta\theta/2$:

$$
f(\mathbf{x},\mathbf{u}) = \begin{bmatrix} x+\Delta s\cos\varphi \\ y+\Delta s\sin\varphi \\ \theta+\Delta\theta \end{bmatrix},\qquad \mathbf{F} = \frac{\partial f}{\partial\mathbf{x}} = \begin{bmatrix} 1&0&-\Delta s\sin\varphi \\ 0&1&\Delta s\cos\varphi \\ 0&0&1 \end{bmatrix}
$$

$$
\mathbf{V} = \frac{\partial f}{\partial\mathbf{u}} = \begin{bmatrix} \frac{\cos\varphi}{2}+\frac{\Delta s}{2b}\sin\varphi & \frac{\cos\varphi}{2}-\frac{\Delta s}{2b}\sin\varphi \\ \frac{\sin\varphi}{2}-\frac{\Delta s}{2b}\cos\varphi & \frac{\sin\varphi}{2}+\frac{\Delta s}{2b}\cos\varphi \\ -1/b & 1/b \end{bmatrix},\qquad \mathbf{M} = k^2\,\mathrm{diag}(|\Delta s_L|, |\Delta s_R|)
$$

**Prediction:** $\mathbf{x}^- = f(\mathbf{x},\mathbf{u})$, $\mathbf{P}^- = \mathbf{F}\mathbf{P}\mathbf{F}^T + \mathbf{V}\mathbf{M}\mathbf{V}^T$.

### 2.2 Observation models

**Baseline** (anchor $i$ at $(x_i,y_i,z_i)$, fixed tag height $h = 0.3$ m, $R_i = \sigma_r^2$):

$$
h_i(\mathbf{x}) = \sqrt{(x-x_i)^2+(y-y_i)^2+(h-z_i)^2},\qquad \mathbf{H}_i = \left[\frac{x-x_i}{h_i},\ \frac{y-y_i}{h_i},\ 0\right]
$$

**Simple:** $\mathbf{z} = [x_{tag}, y_{tag}]^T$, $\mathbf{H} = [\mathbf{I}_2\ \ \mathbf{0}]$, $\mathbf{R} = \sigma_p^2\mathbf{I}_2$.

### 2.3 Correction, gating and initialization

**Correction:**

$$
\begin{gathered}
\boldsymbol\nu = \mathbf{z}-h(\mathbf{x}^-), \quad \mathbf{S} = \mathbf{H}\mathbf{P}^-\mathbf{H}^T+\mathbf{R}, \quad \mathbf{K} = \mathbf{P}^-\mathbf{H}^T\mathbf{S}^{-1} \\
\mathbf{x} = \mathbf{x}^-+\mathbf{K}\boldsymbol\nu, \quad \mathbf{P} = (\mathbf{I}-\mathbf{K}\mathbf{H})\mathbf{P}^-(\mathbf{I}-\mathbf{K}\mathbf{H})^T+\mathbf{K}\mathbf{R}\mathbf{K}^T
\end{gathered}
$$

**Outlier gate (99 %):** each range alone, $\nu_i^2/S_{ii} \le 6.63$; `tag_pose` jointly, $\boldsymbol\nu^T\mathbf{S}^{-1}\boldsymbol\nu \le 9.21$.

**Initialization.** No sensor measures the global heading. The robot is first dead-reckoned in its own frame. After at least 5 UWB positions (trilateration or `tag_pose`) and 1 m of driving, a rigid 2D fit of the dead-reckoned path to them gives the pose; the fit residual sets the initial uncertainty (at least 0.1 m and 0.05 rad).

### 2.4 Covariances

$\sigma_r = \sigma_p = 0.15$ m, $k = 0.02$ m$^{1/2}$ (2 cm per wheel after 1 m). $\sigma_r$ follows from the lab 3 range residuals, $k$ from the lab 2 loop closures, and $\sigma_p$ equals $\sigma_r$ for a fair comparison. A sweep of 16 noise pairs ([sweep](results/sweep.md)) gives a baseline NIS per component of 1.29–1.42, **1.02–1.07**, 0.62–0.69 and 0.30–0.33 for $\sigma_r$ = 0.10, **0.15**, 0.20 and 0.30 m (ideal: 1). Its RMSE to `tag_pose` stays within 0.200–0.234 m over the whole grid. NIS cannot tune $\sigma_p$, because `tag_pose` errors are correlated in time.

## 3. Evaluation

There is no ground truth, so three proxies are used, all from EKF initialization on (12.0, 7.4, 6.0 s): (A) RMSE to `tag_pose`, which itself lags and jumps; (B) maximum distance to calibrated wheel odometry after rigid alignment, with the best lag (positive: method is late); (C) RMSE of predicting the *next* range set from the last position before it arrived. Odometry is aligned either to the UWB fixes before initialization (**start**) or to `tag_pose` over the whole run (**whole**, optimistic).

| A: RMSE to `tag_pose` [m] | `5m_ret` | `square_left` | `square_right` |
|:--|--:|--:|--:|
| EKF baseline | **0.239** | 0.264 | **0.158** |
| EKF simple (corrected by `tag_pose`, partly circular) | 0.152 | 0.253 | 0.119 |
| trilateration (lab 3) | 0.257 | 0.322 | 0.179 |
| robot `/odom`, start | 0.253 | 0.256 | 0.293 |
| calibrated odometry, start | 0.254 | **0.247** | 0.290 |
| calibrated odometry, whole | 0.164 | 0.249 | 0.126 |

| B: max to odometry [m] / lag [s] | `5m_ret` | `square_left` | `square_right` |
|:--|--:|--:|--:|
| EKF baseline | **0.190** / −0.20 | 0.083 / −0.15 | **0.171** / 0.00 |
| EKF simple | 0.368 / +0.15 | **0.076** / +0.20 | 0.203 / +0.05 |
| built-in `tag_pose` | 0.505 / +0.20 | 0.821 / +0.50 | 0.330 / +0.25 |
| trilateration | 0.491 / −0.25 | 0.283 / −0.95 | 0.425 / −0.10 |

| C: next-range RMSE [m] | `5m_ret` | `square_left` | `square_right` |
|:--|--:|--:|--:|
| EKF baseline | **0.176** | 0.160 | **0.173** |
| EKF simple | 0.237 | **0.159** | 0.187 |
| built-in `tag_pose` | 0.235 | 0.238 | 0.195 |
| trilateration | 0.182 | 0.305 | 0.177 |
| robot `/odom`, start | 0.224 | 0.174 | 0.251 |
| calibrated odometry, start | 0.222 | 0.183 | 0.256 |

### Trajectories

| `loc_5m_ret` | `loc_square_left` | `loc_square_right` |
|:--:|:--:|:--:|
| ![loc_5m_ret trajectories](results/loc_5m_ret_xy.png) | ![loc_square_left trajectories](results/loc_square_left_xy.png) | ![loc_square_right trajectories](results/loc_square_right_xy.png) |

*Figure 1. Trajectories in the global frame. Start-aligned odometry keeps its initial heading error; the EKFs correct it.*

### Filter consistency

For the baseline, NIS per accepted component is 1.14, 0.82 and 1.12, with 14/779, 2/88 and 13/554 ranges rejected. Only 91–92 % of updates fall inside the 95 % bound, probably because anchor range biases (−0.13 to −0.19 m on two anchors in two bags) are not modelled. The simple filter has NIS 0.18–0.50.

![Live view of the replayed run](figures/live_view_5m_ret.png)

*Figure 2. Live view after replaying `loc_5m_ret` (`ros2 bag play`): trajectories of all methods, distance to `tag_pose`, and EKF uncertainty.*

## 4. Conclusions

- The **baseline EKF beats trilateration on every bag**: RMSE to `tag_pose` is 7 %, 18 % and 12 % lower and the maximum distance to odometry 2.5–3.4 times lower.
- Against start-aligned odometry it has a lower RMSE on 2 of 3 bags. On `square_left` (only 22 updates, two 10 s gaps) it is 0.017 m worse in A but better in C.
- **Raw ranges are the better observation** (T3): the simple variant inherits the lag and jumps of `tag_pose` and predicts the next ranges worse on 2 of 3 bags (about equal on the third).
- Fusion covers both weaknesses: odometry bridges UWB gaps, UWB removes drift and heading error.
- **Real robot:** in our tests on the physical robot, the EKF methods varied more strongly as the robot's velocity increased. This is a qualitative observation; the numbers above come from the recorded bags only.
- **Limitations:** no ground truth; tag height and zero offset from the axle are assumed; anchor biases are ignored; no output until about 1 m of driving. The `/cmd_vel` variant was not built, as the bags lack that topic.

**Code:** `code/ekf_localization` (offline analysis, ROS 2 `ekf_node` and `live_plot`); usage in [`code/README.md`](../code/README.md), all results in [`results/`](results/results.md).
