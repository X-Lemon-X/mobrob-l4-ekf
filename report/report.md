# Report – Lab 4: EKF localization

**Authors:** Patryk Dudziński, Jakub Staudt

In this lab we combined the wheel odometry from lab 2 with the Decawave UWB ranging from lab 3 in an Extended Kalman Filter. We built two of the T1 variants and compared them against each other, which also covers T3:

| Variant | Prediction | Correction |
|:--|:--|:--|
| **baseline** | wheel velocities, `/joint_states` | UWB ranges, `/tag_status` |
| **simple** | wheel velocities, `/joint_states` | position, `/tag_pose` |

## 1. Data

We worked with the three provided bags of `pioneer4`: `5m_ret`, `square_left` and `square_right` (all prefixed `loc_`). The global frame is the one the four anchors are given in, all mounted at 1.6 m height.

Three things about the data mattered a lot. First, every topic is published at 10 Hz, but the UWB topics just repeat the last value until a new one comes in. The real range sets arrive at only 1.2–6.1 Hz, sometimes with gaps of up to 10 s, so we skip repeats by comparing their content. Second, each wheel velocity turned out to describe the interval *after* its message: that way it matches the encoder distance to 0.2–0.3 mm per step, instead of 1.8–2.8 mm. Third, none of the sensors gives a usable covariance, so we had to estimate every noise value from the data ourselves.

## 2. EKF

### 2.1 Motion model

The state is $\mathbf{x} = [x, y, \theta]^T$: the position of the wheel-axle midpoint and the heading. As control input we use the distance each wheel travelled since the last step, $\mathbf{u} = [\Delta s_L, \Delta s_R]^T = \Delta t\,[v_L, v_R]^T$. With $\Delta s = (\Delta s_L+\Delta s_R)/2$, $\Delta\theta = (\Delta s_R-\Delta s_L)/b$, $b = 0.325$ m, $\varphi = \theta+\Delta\theta/2$:

$$
f(\mathbf{x},\mathbf{u}) = \begin{bmatrix} x+\Delta s\cos\varphi \\ y+\Delta s\sin\varphi \\ \theta+\Delta\theta \end{bmatrix},\qquad \mathbf{F} = \frac{\partial f}{\partial\mathbf{x}} = \begin{bmatrix} 1&0&-\Delta s\sin\varphi \\ 0&1&\Delta s\cos\varphi \\ 0&0&1 \end{bmatrix}
$$

$$
\mathbf{V} = \frac{\partial f}{\partial\mathbf{u}} = \begin{bmatrix} \frac{\cos\varphi}{2}+\frac{\Delta s}{2b}\sin\varphi & \frac{\cos\varphi}{2}-\frac{\Delta s}{2b}\sin\varphi \\ \frac{\sin\varphi}{2}-\frac{\Delta s}{2b}\cos\varphi & \frac{\sin\varphi}{2}+\frac{\Delta s}{2b}\cos\varphi \\ -1/b & 1/b \end{bmatrix},\qquad \mathbf{M} = k^2\,\mathrm{diag}(|\Delta s_L|, |\Delta s_R|)
$$

The prediction step is then $\mathbf{x}^- = f(\mathbf{x},\mathbf{u})$, $\mathbf{P}^- = \mathbf{F}\mathbf{P}\mathbf{F}^T + \mathbf{V}\mathbf{M}\mathbf{V}^T$.

### 2.2 Observation models

In the baseline, every range to anchor $i$ at $(x_i,y_i,z_i)$ is a separate measurement with variance $R_i = \sigma_r^2$. Since all anchors sit at the same height, the tag height can barely be observed, so we simply fix it at $h = 0.3$ m:

$$
h_i(\mathbf{x}) = \sqrt{(x-x_i)^2+(y-y_i)^2+(h-z_i)^2},\qquad \mathbf{H}_i = \left[\frac{x-x_i}{h_i},\ \frac{y-y_i}{h_i},\ 0\right]
$$

In the simple variant we take the tag position as it is: $\mathbf{z} = [x_{tag}, y_{tag}]^T$, $\mathbf{H} = [\mathbf{I}_2\ \ \mathbf{0}]$, $\mathbf{R} = \sigma_p^2\mathbf{I}_2$.

### 2.3 Correction, gating and initialization

**Correction:**

$$
\begin{gathered}
\boldsymbol\nu = \mathbf{z}-h(\mathbf{x}^-), \quad \mathbf{S} = \mathbf{H}\mathbf{P}^-\mathbf{H}^T+\mathbf{R}, \quad \mathbf{K} = \mathbf{P}^-\mathbf{H}^T\mathbf{S}^{-1} \\
\mathbf{x} = \mathbf{x}^-+\mathbf{K}\boldsymbol\nu, \quad \mathbf{P} = (\mathbf{I}-\mathbf{K}\mathbf{H})\mathbf{P}^-(\mathbf{I}-\mathbf{K}\mathbf{H})^T+\mathbf{K}\mathbf{R}\mathbf{K}^T
\end{gathered}
$$

**Outlier gate.** To protect against bad measurements we reject anything beyond the 99 % level: each range is tested on its own, $\nu_i^2/S_{ii} \le 6.63$; the `tag_pose` position is tested as a pair, $\boldsymbol\nu^T\mathbf{S}^{-1}\boldsymbol\nu \le 9.21$.

**Initialization.** No sensor tells us the heading in the global frame, so we can't just start the filter at the first fix. Instead, the robot is dead-reckoned in its own frame at first. Once we have at least 5 UWB positions (from trilateration or `tag_pose`) and about 1 m of driving, we fit a rigid 2D transform of the dead-reckoned path onto them. That gives us the starting pose, heading included, and the fit residual sets the initial uncertainty (at least 0.1 m and 0.05 rad).

### 2.4 Covariances

We settled on $\sigma_r = \sigma_p = 0.15$ m and $k = 0.02$ m$^{1/2}$, which means 2 cm of error per wheel after 1 m. $\sigma_r$ comes from the lab 3 range residuals, $k$ from the lab 2 loop closures, and we set $\sigma_p$ equal to $\sigma_r$ to keep the comparison fair. To check these choices we ran a sweep over 16 noise pairs (`report/results/sweep.md`). For the baseline, the mean NIS per component was 1.29–1.42, **1.02–1.07**, 0.62–0.69 and 0.30–0.33 for $\sigma_r$ = 0.10, **0.15**, 0.20 and 0.30 m (ideally 1). The RMSE to `tag_pose` stayed within 0.200–0.234 m over the whole grid, so the result doesn't hinge on fine tuning. We couldn't tune $\sigma_p$ this way, because the errors of `tag_pose` are correlated in time.

## 3. Evaluation

The bags come without ground truth, so we judged the methods with three imperfect measures, all computed from the moment the EKF starts (12.0, 7.4 and 6.0 s into the three bags):

- **A:** RMSE to `tag_pose`. It is only a reference, since `tag_pose` itself lags and jumps.
- **B:** maximum distance to the calibrated wheel odometry after rigid alignment, plus the best lag (positive means the method is late).
- **C:** RMSE when predicting the *next* range set from the last position before it arrived, so no method is scored on ranges it already used.

Odometry lives in its own frame, so we aligned it in two ways: to the UWB fixes before initialization (**start**, which is all an online method could know) or to `tag_pose` over the whole run (**whole**, which is optimistic).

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

The baseline is close to consistent: its NIS per accepted component is 1.14, 0.82 and 1.12 on the three bags, with 14 of 779, 2 of 88 and 13 of 554 ranges rejected. Only 91–92 % of its updates fall inside the 95 % bound. We suspect this is because two anchors read 0.13–0.19 m short in two of the bags, which our white-noise model doesn't capture. The simple filter is more cautious, with NIS between 0.18 and 0.50.

![Live view of the replayed run](figures/live_view_5m_ret.png)

*Figure 2. Live view after replaying `loc_5m_ret` (`ros2 bag play`): trajectories of all methods, distance to `tag_pose`, and EKF uncertainty.*

## 4. Conclusions

- The **baseline EKF beats trilateration on every bag**. Its RMSE to `tag_pose` is 7 %, 18 % and 12 % lower, and its maximum distance to odometry is 2.5–3.4 times smaller.
- Compared with odometry aligned at the start, the EKF has the lower RMSE on 2 of 3 bags. On `square_left` it is 0.017 m worse in A but better in C. That bag has only 22 updates and two 10 s gaps, so we trust it least.
- **Raw ranges make the better observation** (T3). The simple variant inherits the lag and jumps of `tag_pose` and predicts the next ranges worse on 2 of 3 bags (about equal on the third).
- Fusion pays off both ways: odometry carries the estimate through the UWB gaps, and UWB removes the odometry drift and the initial heading error.
- **Real robot.** When we tried it on the physical robot, the EKF results varied more and more as we increased the robot's speed. This is only what we noticed; all numbers above come from the recorded bags.
- **Limitations.** There is no ground truth, the tag height and its zero offset from the axle are assumed, anchor biases are not modelled, and the filter gives no output until the robot has driven about 1 m. We did not build the `/cmd_vel` variant because the bags don't contain that topic.

**Code.** The implementation is in `code/ekf_localization`: offline analysis, the ROS 2 `ekf_node` and the `live_plot` view. Usage is described in `code/README.md`, and all results are in `report/results/`.
