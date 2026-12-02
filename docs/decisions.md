# Decisions

Newest first. One entry per decision: what, why, and where it is described.

## 2026-12-02 — Implementation

- **Lab 3 packages `beacon_localization` and `decawave_msgs` copied unchanged
  into `code/`** (answers Q8 with its default; not explicitly confirmed by
  the user). Why: the submitted archive must run on its own.
  → [code/README.md](../code/README.md)
- **Wheel speed held from the previous `joint_states` message (zero-order
  hold).** Why: encoder ticks over k−1→k match `velocity[k−1]·Δt` to
  0.2–0.3 mm; `velocity[k]` is 1.8–2.8 mm off per step.
  → [ekf-implementation.md](knowledge/ekf-implementation.md#control-input-and-timing)
- **Heading initialized by a rigid fit after ≥ 5 fixes spanning ≥ 1 m**
  (answers Q9). Why: no sensor measures global heading; a wrong large-σ
  start risks a bad linearization.
  → [ekf-implementation.md](knowledge/ekf-implementation.md#initialization)
- **Noise: σ_r = 0.15 m, σ_p = 0.15 m, k = 0.02 m^½** (answers Q10). Why:
  baseline NIS/dim = 1.03 in the sweep; NIS hardly depends on k (lab 2
  closures support it); σ_p is not tunable by NIS because `tag_pose` errors
  are time-correlated.
  → [ekf-results.md](knowledge/ekf-results.md#noise-sweep)
- **Mean NIS uses only accepted components.** Why: rejected outliers
  dominated the mean (simulation: 1.41 instead of 0.46).
  → [ekf-implementation.md](knowledge/ekf-implementation.md#consistency-metric)
- **Score all methods from EKF initialization on, odometry with start fit
  and whole-run fit, plus next-range prediction.** Why: equal intervals,
  and no method is scored on data it used.
  → [ekf-results.md](knowledge/ekf-results.md#how-it-is-scored)
- ~~**Results in `results/` (not `report/`) for now.**~~ Superseded on
  2026-12-02: results are generated into `report/results/` (as in lab 3) and
  the duplicate `results/` was removed, so the repo holds one copy.

## 2026-12-02 — Scope

- **Implement both simple (variant 1, `tag_pose`) and baseline (variant 2,
  ranges); harder (variant 3, `cmd_vel`) is optional** (answers Q12).
  Why: both share the prediction step, so the second costs only one update
  function, and comparing them covers T3. Variant 3 needs a live robot.
  → [0001](proposals/0001-ekf-localization.md), [prep](../prep/README.md)

## 2026-12-02 — Starting point

- **Use the three provided bags in `data/` as the main dataset.** Why: they
  are the course data, identical to the lab 3 bags, so every lab 3
  measurement and result applies unchanged.
  → [data.md](knowledge/data.md)
- **Variant 3 (`cmd_vel`) is not possible on the provided bags.** Why: the
  bags contain no `/cmd_vel` topic. Only a live run could enable it (Q13).
  → [assignment.md](knowledge/assignment.md#t1-ekf-localization-pick-one-variant)
