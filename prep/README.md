# Lab 4 prep: EKF localization, study notes

Study notes for the lab 4 preparation (written 2026-12-02). They cover the
four preparation points of the assignment for **our** robot and data:

1. [Motion and observation models](#2-motion-model-shared-by-simple-and-baseline)
2. [EKF components](#5-the-ekf-loop)
3. [Evaluation framework](#9-evaluation-framework)
4. [Covariance matrices](#7-covariance-matrices-q-and-r)

Scope:
- **simple** (variant 1): wheel velocities + `/tag_pose`
- **baseline** (variant 2): wheel velocities + ranges from `/tag_status`
- **harder** (variant 3): `/cmd_vel` + ranges. Optional, and only on a
  live robot, because the bags have no `/cmd_vel`.

Units: metres, seconds, radians. Global frame = the anchor frame (anchor
`1419` at the origin, all anchors at z = 1.6 m). Sensor details:
[docs/knowledge/data.md](../docs/knowledge/data.md).

---

## 1. Big picture

| Source | Good | Bad |
|---|---|---|
| Wheel odometry (`joint_states`, 10 Hz) | smooth, fast, no lag, very accurate over short distances | drifts without bound; only knows motion *relative* to the start, not where the start is |
| UWB (`tag_status` / `tag_pose`, 1.2–6.1 Hz) | absolute position in the global frame, no drift | noisy (~0.1–0.2 m), slow, gaps of 1–10 s; `tag_pose` lags 0.2–0.5 s |

The EKF uses odometry to **predict** where the robot is, and UWB to
**correct** the prediction. How much it trusts each source comes from the
covariances: odometry uncertainty $\mathbf{P}$ grows with every predicted
step, and each UWB update shrinks it again.

The "Extended" part: the motion and range models are nonlinear (sin, cos,
square root). The EKF linearizes them around the current estimate with
Jacobians ($\mathbf{F}$, $\mathbf{V}$, $\mathbf{H}$) and then applies the
ordinary Kalman filter equations.

---

## 2. Motion model (shared by simple and baseline)

### State

$$
\mathbf{x} = \begin{bmatrix} x \\ y \\ \theta \end{bmatrix}, \qquad
\mathbf{P} = \operatorname{cov}(\mathbf{x}) \in \mathbb{R}^{3\times3}
$$

$(x, y)$ is the midpoint of the wheel axle and $\theta$ the heading, both
in the global frame. The tag height is a fixed parameter $h = 0.3$ m (not
measured yet). We don't estimate it, because all anchors share the same
height, which makes it almost unobservable.

### Control input: wheel distances

`joint_states.velocity` = linear wheel speed in **mm/s** (found in lab 2).
Messages come every $\Delta t = 0.1$ s. Per step:

$$
\mathbf{u}_k = \begin{bmatrix} \Delta s_L \\ \Delta s_R \end{bmatrix}
= \frac{\Delta t}{1000}\begin{bmatrix} v_L \\ v_R \end{bmatrix}
$$

$$
\Delta s = \frac{\Delta s_L + \Delta s_R}{2} \;\;\text{(distance of the centre)}, \qquad
\Delta\theta = \frac{\Delta s_R - \Delta s_L}{b} \;\;\text{(rotation)}, \qquad b = 0.325\text{ m}
$$

### Motion model $f$ (midpoint integration, as in lab 2)

The robot moves $\Delta s$ in the direction it faces **halfway through the
turn**, $\varphi = \theta + \Delta\theta/2$:

$$
\mathbf{x}_k = f(\mathbf{x}_{k-1}, \mathbf{u}_k) =
\begin{bmatrix}
x + \Delta s \cos\varphi \\
y + \Delta s \sin\varphi \\
\theta + \Delta\theta
\end{bmatrix}
$$

### Jacobian $\mathbf{F}$ (with respect to the state)

Differentiate each row of $f$ by $x$, $y$ and $\theta$. Only $\varphi$
depends on $\theta$ (with $\partial\varphi/\partial\theta = 1$):

$$
\mathbf{F} = \frac{\partial f}{\partial \mathbf{x}} =
\begin{bmatrix}
1 & 0 & -\Delta s \sin\varphi \\
0 & 1 & \Delta s \cos\varphi \\
0 & 0 & 1
\end{bmatrix}
$$

What it means: an error in heading turns into a sideways position error,
in proportion to the distance driven. These off-diagonal terms create the
$x$–$\theta$ and $y$–$\theta$ correlations that later let position
measurements correct the heading.

### Jacobian $\mathbf{V}$ (with respect to the wheel distances)

It maps wheel noise into state noise. It uses
$\partial\Delta s/\partial\Delta s_{L,R} = \tfrac12$ and
$\partial\Delta\theta/\partial\Delta s_{L} = -\tfrac1b$,
$\partial\Delta\theta/\partial\Delta s_{R} = +\tfrac1b$, so
$\partial\varphi/\partial\Delta s_{L,R} = \mp\tfrac{1}{2b}$:

$$
\mathbf{V} = \frac{\partial f}{\partial \mathbf{u}} =
\begin{bmatrix}
\frac{1}{2}\cos\varphi + \frac{\Delta s}{2b}\sin\varphi &
\frac{1}{2}\cos\varphi - \frac{\Delta s}{2b}\sin\varphi \\[3pt]
\frac{1}{2}\sin\varphi - \frac{\Delta s}{2b}\cos\varphi &
\frac{1}{2}\sin\varphi + \frac{\Delta s}{2b}\cos\varphi \\[3pt]
-\frac{1}{b} & \frac{1}{b}
\end{bmatrix}
$$

The process noise in state space is then
$\mathbf{Q}_k = \mathbf{V}_k \mathbf{M}_k \mathbf{V}_k^T$, where
$\mathbf{M}_k$ is the covariance of the wheel distances (section 7).

> Check: $\mathbf{F}$, $\mathbf{V}$ and $\mathbf{H}_i$ were compared with
> finite differences on 1000 random states. The largest difference was
> $2\cdot10^{-9}$ (2026-12-02).

The midpoint rule is accurate enough: the fastest turn in the bags is
2.45 rad/s, which is 0.25 rad per 0.1 s step.

---

## 3. Observation model, simple variant (`/tag_pose`)

The tag already computes its position. We treat it as a direct measurement
of $(x, y)$:

$$
\mathbf{z} = \begin{bmatrix} x_\text{tag} \\ y_\text{tag} \end{bmatrix}
= \mathbf{H}\mathbf{x} + \mathbf{v}, \qquad
\mathbf{H} = \begin{bmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \end{bmatrix}, \qquad
\mathbf{v} \sim \mathcal{N}(\mathbf{0}, \sigma_p^2\mathbf{I}_2)
$$

The model is linear, so $\mathbf{H}$ is constant and the update is an
ordinary Kalman update. Only the prediction is "extended".

Use only **changed** `tag_pose` messages; the topic repeats old values at
10 Hz.

Known weaknesses (worth discussing in the report):
- `tag_pose` lags 0.2–0.5 s behind the robot, and the EKF inherits the lag.
- It is already filtered inside the tag, so its errors are correlated in
  time. The KF assumes independent noise, so it becomes overconfident.
- It jumps by up to ~1 m right after measurement gaps. The outlier gate
  (section 5) is needed.

---

## 4. Observation model, baseline variant (ranges from `/tag_status`)

Each message holds 3–4 anchors with their positions $(x_i, y_i, z_i)$ and
measured ranges $r_i$. For one anchor:

$$
z_i = h_i(\mathbf{x}) + v_i, \qquad
h_i(\mathbf{x}) = \sqrt{(x - x_i)^2 + (y - y_i)^2 + (h - z_i)^2}, \qquad
v_i \sim \mathcal{N}(0, \sigma_r^2)
$$

### Jacobian $\mathbf{H}_i$

$$
\mathbf{H}_i = \frac{\partial h_i}{\partial \mathbf{x}} =
\begin{bmatrix} \dfrac{x - x_i}{h_i} & \dfrac{y - y_i}{h_i} & 0 \end{bmatrix}
$$

What it means: the first two entries form the unit vector from the anchor
to the robot, slightly shortened by the height difference. A range tells
you only how far you are **along that direction**. Moving sideways doesn't
change the range. One range constrains one direction; two or more anchors
in different directions fix the position.

The $\theta$ entry is **0**, because a range doesn't depend on heading.
Heading gets corrected only through the correlation in $\mathbf{P}$ that
$\mathbf{F}$ built up while driving. While the robot stands still, heading
is not observable at all.

### Stacking one range set

$$
\mathbf{z} = \begin{bmatrix} r_1 \\ \vdots \\ r_n \end{bmatrix}, \quad
h(\mathbf{x}) = \begin{bmatrix} h_1(\mathbf{x}) \\ \vdots \\ h_n(\mathbf{x}) \end{bmatrix}, \quad
\mathbf{H} = \begin{bmatrix} \mathbf{H}_1 \\ \vdots \\ \mathbf{H}_n \end{bmatrix}, \quad
\mathbf{R} = \sigma_r^2\mathbf{I}_n
$$

Updating with all ranges at once is the same as updating one by one,
because $\mathbf{R}$ is diagonal.

### Why the baseline is expected to beat the simple variant
- It uses the raw ranges, so there is no lag from the tag's internal
  filter.
- A set with only 2–3 good ranges still helps. A position fix needs ≥ 3.
- Bad ranges can be rejected one at a time, instead of a whole position.

### Tag offset (optional refinement)
If the tag sits a distance $d$ ahead of the axle, the tag position is
$(x_t, y_t) = (x + d\cos\theta,\; y + d\sin\theta)$. It replaces
$(x, y)$ in $h_i$, and the $\theta$ entry of $\mathbf{H}_i$ becomes
$\big[-(x_t - x_i)\,d\sin\theta + (y_t - y_i)\,d\cos\theta\big]/h_i$.
The same applies to the simple variant. Default $d = 0$ (not measured).

---

## 5. The EKF loop

### Prediction, on every `joint_states` message

$$
\hat{\mathbf{x}}^-_k = f(\hat{\mathbf{x}}_{k-1}, \mathbf{u}_k)
\qquad
\mathbf{P}^-_k = \mathbf{F}_k \mathbf{P}_{k-1} \mathbf{F}_k^T + \mathbf{V}_k \mathbf{M}_k \mathbf{V}_k^T
$$

After each step, wrap $\theta$ into $(-\pi, \pi]$.

### Correction, on every new measurement

| Symbol | Formula | Meaning |
|---|---|---|
| innovation | $\boldsymbol{\nu} = \mathbf{z} - h(\hat{\mathbf{x}}^-)$ | what we measured minus what we expected to measure |
| innovation covariance | $\mathbf{S} = \mathbf{H}\mathbf{P}^-\mathbf{H}^T + \mathbf{R}$ | how large $\boldsymbol{\nu}$ should be (state uncertainty + sensor noise) |
| Kalman gain | $\mathbf{K} = \mathbf{P}^-\mathbf{H}^T\mathbf{S}^{-1}$ | how much of $\boldsymbol{\nu}$ to believe, and how to spread it over $x, y, \theta$ |
| state update | $\hat{\mathbf{x}} = \hat{\mathbf{x}}^- + \mathbf{K}\boldsymbol{\nu}$ | move the estimate towards the measurement |
| covariance update | $\mathbf{P} = (\mathbf{I}-\mathbf{K}\mathbf{H})\mathbf{P}^-(\mathbf{I}-\mathbf{K}\mathbf{H})^T + \mathbf{K}\mathbf{R}\mathbf{K}^T$ | uncertainty shrinks |

The covariance update is the Joseph form. It is algebraically equal to
$(\mathbf{I}-\mathbf{K}\mathbf{H})\mathbf{P}^-$ but keeps $\mathbf{P}$
symmetric and positive definite despite rounding.

Intuition for $\mathbf{K}$: if $\mathbf{P}^-$ is large (we have been
driving blind), $\mathbf{K}$ is large and we jump towards the measurement.
If $\mathbf{R}$ is large (bad sensor), $\mathbf{K}$ is small and we mostly
keep the prediction.

### Outlier gate (NIS = normalized innovation squared)

$$
\epsilon = \boldsymbol{\nu}^T\mathbf{S}^{-1}\boldsymbol{\nu}
\;\sim\; \chi^2_{n} \quad\text{if the filter is consistent}
$$

| Variant | Test | Reject if |
|---|---|---|
| baseline | each range on its own, $\epsilon_i = \nu_i^2 / S_{ii}$ | $\epsilon_i > \chi^2_{1,\,0.99} = 6.63$ |
| simple | the 2D position | $\epsilon > \chi^2_{2,\,0.99} = 9.21$ |

After a long gap $\mathbf{S}$ is large, so the gate opens up
automatically.

### Handling our data stream

- Process the messages of all topics in **timestamp order**.
- **Skip repeated range sets.** `tag_status` repeats the old set at 10 Hz.
  Only 35–201 of 314–573 messages per bag are new. Feeding repeats would
  count one measurement many times and make the filter overconfident.
- **Gaps (1–10 s, robot drives up to 1.85 m).** Run prediction only;
  $\mathbf{P}$ grows; the first ranges after the gap get a large gain.
- **Timing.** A range set falls between two `joint_states` messages.
  Predict up to the measurement time with a partial step ($\mathbf{u}$
  scaled by the time fraction). Updating at the last prediction time
  instead costs up to $0.66\text{ m/s}\cdot0.1\text{ s} = 6.6$ cm.

### Pseudo-code

```
initialize x̂, P                                  (section 6)
for msg in all messages, sorted by time:
    joint_states:   u = (v_L, v_R)·Δt/1000
                    x̂ = f(x̂, u);  P = F P Fᵀ + V M Vᵀ
    tag_status:     (baseline) skip if same as last set
                    for each anchor: ν_i = r_i − h_i(x̂),  S_i = H_i P H_iᵀ + σ_r²
                    keep anchors with ν_i²/S_i ≤ 6.63
                    stacked update with the kept anchors
    tag_pose:       (simple) skip if unchanged
                    ν = z − [x, y],  gate with 9.21, update
    store t, x̂, P, NIS
```

---

## 6. Initialization

- **Position:** the first lab 3 trilateration fix, with
  $\sigma_{xy} = 0.3$ m. For the simple variant, the first `tag_pose`.
- **Heading:** no sensor measures it in the global frame. In all three
  bags the robot stands still for the first 3.0–6.2 s, so heading can only
  be found once it moves.
  - **Recommended:** let odometry run until the robot has travelled
    ≥ 1 m. Then fit a rigid 2D transform (rotation + translation) from the
    odometry positions to the UWB positions in that window (lab 3 has
    `rigid_transform_2d`). This gives $x, y, \theta$, and the fit residual
    gives a realistic $\sigma_\theta$ (≈ 0.1–0.2 rad). Start the EKF there.
  - **Alternative:** $\theta_0 = 0$ with $\sigma_\theta = \pi$. This is
    risky: with a heading wrong by tens of degrees the linearization is
    poor, and the EKF can settle on a wrong heading. Good as an experiment,
    not as the default.

$$
\mathbf{P}_0 = \operatorname{diag}(0.3^2,\; 0.3^2,\; \sigma_{\theta,0}^2)
$$

---

## 7. Covariance matrices Q and R

### Range noise $\sigma_r$ (baseline)

The bags have almost no static data: 1–2 new range sets before the robot
moves. So we measured the residual of each range against the lab 3
least-squares fix, using 4-anchor sets (2026-12-02). Values are mean / std
in metres:

| Anchor | `loc_5m_ret` | `loc_square_left` | `loc_square_right` |
|---|---|---|---|
| `0FB6` | −0.165 / 0.092 | +0.007 / 0.082 | −0.132 / 0.095 |
| `1419` | +0.010 / 0.074 | −0.008 / 0.051 | +0.036 / 0.071 |
| `51B8` | −0.164 / 0.098 | +0.023 / 0.134 | −0.190 / 0.109 |
| `5898` | −0.014 / 0.105 | −0.016 / 0.072 | +0.069 / 0.087 |

- The fix fits 2 unknowns to 4 ranges, so it absorbs part of the error.
  The true std is ≈ $\sqrt{4/2} = 1.4\times$ larger: **≈ 0.07–0.19 m**.
- `0FB6` and `51B8` read 0.13–0.19 m short in two bags. These are biases,
  not noise (cause unknown: anchor coordinates, NLOS or antenna delay).
- **Start value: $\sigma_r = 0.15$ m.** It covers both the noise and the
  biases. Tune in 0.10–0.30 m.

### `tag_pose` noise $\sigma_p$ (simple)

Static std is 0.002–0.06 m, but while moving the errors are much larger
(lag, ~1 m jumps). **Start value: $\sigma_p = 0.15$ m.** A smaller value
would make the filter trust a lagging signal too much.

### Process noise $\mathbf{M}$ (wheel distances)

$$
\mathbf{M}_k = \operatorname{diag}\!\left(k^2|\Delta s_L|,\; k^2|\Delta s_R|\right)
$$

The variance grows **linearly with distance** (random-walk errors per
wheel). It is zero when the wheels don't turn: a robot standing still
doesn't drift.

- Evidence: after calibration, lab 2 odometry closes the loops in these
  bags to 0.5–8 cm over 5–10 m (the raw scale error was 2.4 %).
- **Start value: $k = 0.02\ \text{m}^{1/2}$.** That is 2 cm per wheel
  after 1 m and 6 cm after 10 m, which gives
  $\sigma_\theta \approx \sqrt2\cdot0.063/0.325 \approx 0.27$ rad after
  10 m. This is deliberately a bit pessimistic, so the filter trusts the
  ranges enough to fix heading.
- Optional: extra noise proportional to $|\Delta\theta|$, because the
  Pioneer slips more in turns.

### Tuning procedure

1. Fix $\sigma_r$ and sweep $k \in \{0.01, 0.02, 0.05\}$.
2. Choose the values where the mean NIS ≈ the number of measurements per
   update and ≈ 95 % of NIS values lie inside the 95 % $\chi^2$ bounds.
3. Check that the $3\sigma$ bounds cover the distance to the odometry
   cross-check.
4. **Use one parameter set for all three bags.** Tuning per bag is
   overfitting.

---

## 8. Worked example (one predict + one update)

Computed with numpy on 2026-12-02. Use it to check your own code.

**Start:** $\hat{\mathbf{x}} = [2.0,\; 1.0,\; 30°=0.5236]$,
$\mathbf{P} = \operatorname{diag}(0.01, 0.01, 0.01)$.

**Predict** with $v_L = 280$ mm/s, $v_R = 320$ mm/s, $\Delta t = 0.1$ s,
$k = 0.02$:

- $\Delta s_L = 0.028$, $\Delta s_R = 0.032$, $\Delta s = 0.030$,
  $\Delta\theta = 0.01231$, $\varphi = 0.52975$
- $\hat{\mathbf{x}}^- = [2.02589,\; 1.01516,\; 0.53591]$
- $\mathbf{F} = \begin{bmatrix}1&0&-0.01516\\0&1&0.02589\\0&0&1\end{bmatrix}$,
  $\mathbf{V} = \begin{bmatrix}0.45479&0.40814\\0.21283&0.29249\\-3.07692&3.07692\end{bmatrix}$,
  $\mathbf{M} = \operatorname{diag}(1.12, 1.28)\cdot10^{-5}$
- $\mathbf{P}^- = \begin{bmatrix}0.01001&0&-0.00015\\0&0.01001&0.00026\\-0.00015&0.00026&0.01023\end{bmatrix}$
  (note the new $x$–$\theta$ and $y$–$\theta$ terms)

**Baseline update** with anchors `1419` (0, 0, 1.6) → $r = 2.65$ and
`0FB6` (7.233, 0, 1.6) → $r = 5.30$, $\sigma_r = 0.15$, $h = 0.3$:

- $h(\hat{\mathbf{x}}^-) = [2.61243,\; 5.46210]$,
  $\boldsymbol{\nu} = [0.03757,\; -0.16210]$
- $\mathbf{H} = \begin{bmatrix}0.77548&0.38859&0\\-0.95332&0.18586&0\end{bmatrix}$
- $\mathbf{S} = \begin{bmatrix}0.03003&-0.00667\\-0.00667&0.03194\end{bmatrix}$,
  per-range NIS $= [0.047,\; 0.823]$ → both pass the gate
- $\mathbf{K} = \begin{bmatrix}0.20137&-0.25659\\0.14937&0.08949\\0.00088&0.00623\end{bmatrix}$
  (the $\theta$ row is tiny but not zero: that is the correlation at work)
- $\hat{\mathbf{x}} = [2.07505,\; 1.00627,\; 0.53493]$,
  $\operatorname{diag}\mathbf{P} = [0.00600,\; 0.00926,\; 0.01023]$
- $x$ shrank the most, because both anchors lie roughly along the
  x-axis. $y$ shrank less, and $\theta$ barely changed.

**Simple update** instead, with `tag_pose` $= (2.10, 1.05)$,
$\sigma_p = 0.15$:

- $\boldsymbol{\nu} = [0.07411,\; 0.03484]$, NIS $= 0.206$
- $\mathbf{K} = \begin{bmatrix}0.30784&0\\0&0.30787\\-0.00465&0.00809\end{bmatrix}$
- $\hat{\mathbf{x}} = [2.04870,\; 1.02588,\; 0.53584]$,
  $\operatorname{diag}\mathbf{P} = [0.00693,\; 0.00693,\; 0.01022]$

---

## 9. Evaluation framework

This reuses the lab 3 framework (see
[lab3-baseline.md](../docs/knowledge/lab3-baseline.md#evaluation-framework))
and adds checks for the filter.

**Methods on all three bags:** EKF baseline, EKF simple, beacon LS
(lab 3), `tag_pose`, robot `odom`, our lab 2 odometry (calibrated ticks).

**No ground truth.** We use two references that have different errors:
1. `tag_pose`: global, but lags and has outliers.
2. Calibrated tick odometry: smooth, no lag, but drifts. It is
   rigid-aligned, with a best-lag search (lab 3 `crosscheck.py`).

A good EKF is close to both: no lag against odometry, and no drift against
`tag_pose`.

**Metrics:** mean, RMSE, median, p95 and max distance; loop closure; best
lag.

**Fairness:** the EKF and beacon LS are in the global frame and get no
alignment. Report odometry two ways: with the whole-run best fit (lab 3,
optimistic), and aligned only on the EKF initialization window (what an
online method really knows). Score every method from EKF initialization
to the end of the bag.

**Consistency (filter only):**
- NIS over time: the mean should ≈ the number of measurements per
  update, with ~95 % inside the bounds.
- $3\sigma$ bands of $x, y, \theta$ over time: they should grow in gaps
  and shrink after updates.
- The number of rejected (gated) measurements.

**Figures for the report:** trajectories with anchors and $2\sigma$
ellipses, error against `tag_pose` over time, NIS over time, $\sigma$
over time with gaps shaded.

---

## 10. Harder variant (optional): `/cmd_vel`

Only possible with a live robot or a new recording that includes
`/cmd_vel`. Here the input is the command $\mathbf{u} = [v, \omega]^T$,
with $\Delta s = v\Delta t$ and $\Delta\theta = \omega\Delta t$. $f$ and
$\mathbf{F}$ are unchanged, and

$$
\mathbf{V}_{cmd} = \frac{\partial f}{\partial [v, \omega]} =
\begin{bmatrix}
\Delta t\cos\varphi & -\tfrac12\Delta s\,\Delta t\sin\varphi \\
\Delta t\sin\varphi & \tfrac12\Delta s\,\Delta t\cos\varphi \\
0 & \Delta t
\end{bmatrix}
$$

A command is what the robot was *told* to do, not what it did
(acceleration limits, delays, slip). So $\mathbf{M}$ must be much larger,
e.g. $\sigma_v = \alpha_1|v| + \alpha_2|\omega|$ and
$\sigma_\omega = \alpha_3|v| + \alpha_4|\omega|$, and the commands must be
held between messages (zero-order hold). Expect it to be worse than the
baseline. That comparison is itself a result.

---

## 11. Self-check questions

1. Why does a range observation have a zero in the $\theta$ column of
   $\mathbf{H}_i$, yet the filter still corrects $\theta$?
2. What happens to $\mathbf{P}$ during a 10 s measurement gap, and how does
   that change the first update after the gap?
3. Why must repeated `tag_status` messages be skipped? What would go wrong
   if they weren't?
4. Why is $\mathbf{M}$ proportional to $|\Delta s|$ and not constant per
   step?
5. Why is the simple variant likely to lag behind the robot, and why can
   the baseline avoid that?
6. A range has NIS = 12. What do you do with it, and why?
7. Why can't we just start with $\theta_0 = 0$ and a huge $\sigma_\theta$?
8. Why isn't it fair to compare the EKF with odometry aligned over the
   whole run?

---

## 12. Checklist for the lab session (if a robot is available)

| Measurement | How | Gives |
|---|---|---|
| Static range noise | Robot still for 60 s, record `tag_status` and `tag_pose` | $\sigma_r$ per anchor, biases, $\sigma_p$ |
| Tag height and offset | Tape measure | $h$, $d$ |
| Odometry noise | Drive 3–5 m straight and back, 360° in place, against floor marks | $k$, slip in turns |
| `cmd_vel` run | Record with `/cmd_vel` | harder variant |

```bash
ros2 bag record -o run1 /pioneerX/tag_status /pioneerX/tag_pose \
    /pioneerX/odom /pioneerX/joint_states /pioneerX/cmd_vel
```
