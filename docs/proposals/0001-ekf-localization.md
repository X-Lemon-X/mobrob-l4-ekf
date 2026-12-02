# 0001 EKF localization (T1–T3)

Status: done · Date: 2026-12-02

> Implemented 2026-12-02. The code as built is described in
> [ekf-implementation.md](../knowledge/ekf-implementation.md), and the
> results are in [ekf-results.md](../knowledge/ekf-results.md). Deviations
> from this plan: control is held from the previous `joint_states` message
> (zero-order hold, found in the data); mean NIS uses only accepted
> components; T3 candidates 2 (ticks) and 4 (tag offset) were not built;
> a ground-truth-free metric, next-range prediction, was added.

## Problem

Lab 2 odometry is smooth and fast (10 Hz) but drifts and has no global
frame. Lab 3 trilateration is global and drift-free but noisy, slow
(1.2–6.1 Hz) and has gaps of up to 10 s. An EKF should combine both.
Requirements: [assignment.md](../knowledge/assignment.md). Data and frame:
[data.md](../knowledge/data.md).

## Proposal

Implement both variant 1 (simple: wheel velocities + `tag_pose`) and
variant 2 (baseline: wheel velocities + ranges); they share the prediction
step. Variant 3 (`cmd_vel`) is optional (decided 2026-12-02, Q12).
Full derivations, the worked example and the covariance values are in the
study notes [prep/README.md](../../prep/README.md); this page is the build
plan.

### State and frame
`x = [x, y, θ]^T` in the global (anchor) frame, metres and radians.
Covariance `P` (3×3). Tag height `h` is a fixed parameter (0.3 m, Q1).

### Prediction (every `joint_states` message, 10 Hz)
Control from `joint_states.velocity` (mm/s → m/s):
`ds_L = v_L·Δt`, `ds_R = v_R·Δt`, `ds = (ds_L + ds_R)/2`,
`dθ = (ds_R − ds_L)/b`, `b = 0.325 m`.

```
f(x, u) = [ x + ds·cos(θ + dθ/2)
            y + ds·sin(θ + dθ/2)
            θ + dθ ]

F = ∂f/∂x = [ 1  0  −ds·sin(θ + dθ/2)
              0  1   ds·cos(θ + dθ/2)
              0  0   1 ]

V = ∂f/∂[ds_L, ds_R] =
    [ cos(φ)/2 + ds·sin(φ)/(2b)    cos(φ)/2 − ds·sin(φ)/(2b)
      sin(φ)/2 − ds·cos(φ)/(2b)    sin(φ)/2 + ds·cos(φ)/(2b)
      −1/b                          1/b ]          with φ = θ + dθ/2

M = diag(k²·|ds_L| + σ0², k²·|ds_R| + σ0²)        (wheel noise grows with distance)
P⁻ = F P Fᵀ + V M Vᵀ
```

Start values `k = 0.02 m^½`, `σ0 = 0` (Q10). Ticks instead of velocities are a
T3 option (Q11).

### Correction, variant 2: ranges from `tag_status`
Only on a *new* range set (repeats skipped, as in lab 3). For each anchor
`i` with position `(x_i, y_i, z_i)` and range `r_i`:

```
h_i(x) = sqrt((x − x_i)² + (y − y_i)² + (h − z_i)²)
H_i    = [ (x − x_i)/h_i   (y − y_i)/h_i   0 ]
R_i    = σ_r²                                   (σ_r = 0.15 m, Q10)
```

Stack all anchors of the set (or update one by one; same result for
independent `R`). Standard update:
`y = z − h(x⁻)`, `S = H P⁻ Hᵀ + R`, `K = P⁻ Hᵀ S⁻¹`,
`x = x⁻ + K y`, `P = (I − K H) P⁻` (Joseph form for numerical safety).
Wrap `θ` after each step.

Outlier gate: skip a range whose normalized innovation `y_i²/S_i` exceeds
the χ²(1) 99 % bound 6.63. Log NIS for consistency checking.

θ has no direct measurement; it is corrected only through the `x`–`θ` and
`y`–`θ` correlations that build up while the robot drives.

### Correction, variant 1: `tag_pose`
On each changed `tag_pose`: `z = [x_tag, y_tag]`,
`H = [[1, 0, 0], [0, 1, 0]]`, `R = σ_p²·I` (σ_p = 0.15 m, Q10), χ²(2) 99 % gate 9.21. Known weakness: `tag_pose` lags
0.2–0.5 s and is already filtered, so its errors are time-correlated.

### Initialization
Position: first lab 3 trilateration fix, `P_xy = σ_fix²·I`.
Heading: unknown in the global frame (Q9). Default: after ≥ 1 m of
travel, rigid-fit the odometry positions to the UWB positions in that
window (`rigid_transform_2d`) and start the EKF there. `θ0 = 0` with
`σ_θ = π` only as an experiment.

### Timing
Process messages from all topics in bag-timestamp order. Before an update,
predict to the measurement time.

### Code layout
New package `code/ekf_localization/` (plain Python core, optional ROS 2
node), using the lab 3 modules listed in
[lab3-baseline.md](../knowledge/lab3-baseline.md) for bag reading,
decoding, odometry and evaluation (copy or reuse: Q8).
Planned files: `ekf.py` (generic predict/update), `models.py` (motion and
observation models with Jacobians), `runner.py` (event loop over a bag),
`analyze.py` (results tables and figures for the report).

### Evaluation (T2)
- Compare on all 3 bags: EKF v2, EKF v1, beacon LS, `tag_pose`, robot
  `odom`, our odometry. Same metrics and tables as lab 3.
- Fairness: EKF and beacon LS are in the global frame and need **no**
  alignment. Report odometry both with the lab 3 whole-run alignment and
  with alignment on the first few seconds only, because the whole-run fit
  hides drift.
- Second reference: calibrated tick odometry cross-check (lab 3
  `crosscheck.py`): max distance and lag. EKF should have no lag and no
  1 m outliers after gaps.
- Consistency: NIS over time and the fraction inside the χ² bound; `σ`
  ellipses in the trajectory plot.
- Behaviour in gaps: EKF error during the 10 s gaps of `loc_square_left`.

### T3 comparison candidates
1. Variant 1 (`tag_pose`) vs variant 2 (ranges): decided, always done.
2. Control from velocities vs from calibrated ticks.
3. Effect of `Q`/`R` scaling (a small sweep), with and without gating.
4. Tag offset from the axle in the observation model (needs Q3).
5. Variant 3 (`cmd_vel`) only if we get a live run.

## Alternatives

- **Variant 1 only.** Simplest, but `tag_pose` is a lagging, filtered
  signal with outliers, so the EKF would inherit its lag.
- **Variant 3 (`cmd_vel`).** Not possible on the provided bags (no topic).
  Optional, only with new data.
- **Trilateration fix as a position observation (loosely coupled).**
  Simpler `H`, but discards information when only 2–3 ranges arrive and
  needs the LS fix's covariance. Range observations (tightly coupled) use
  every range directly.
- **UKF / particle filter.** Not asked for; maybe later in T3.

## Open questions
[Q1](../open-questions.md), Q3, Q8, Q9, Q10, Q11, Q13.
