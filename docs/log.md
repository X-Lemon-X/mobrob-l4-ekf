# Project log

Chronological record of meetings and work sessions, newest first.
Each entry: what happened, decisions, and next steps. Details live in the
linked pages; this file is the short version.

---

## 2026-12-02 — Report written

**Done**
- `report/report.md`: data, EKF formulas, covariances and how they were
  chosen, implementation, evaluation method, results (T2), simple vs
  baseline (T3), conclusions. Figures generated into `report/results/`;
  live view screenshot in `report/figures/`.
- Removed the duplicate `results/`; `code/results/` is git-ignored.
- Fixed a broken table header (`|r|` split the columns), plus a test that
  checks the column count of every table.

**Found**
- No sensor publishes a covariance (`/odom` covariances are all zero) →
  [data.md](knowledge/data.md#uncertainty-fields-in-the-messages-checked-2026-12-02)
- `data/README.md` holds a copy of the lab 3 code README, not a data
  description (it was like that in the first commit).

**Next**
- Confirm the authors (Q7: copied from lab 3).
- Merge `lab4-ekf` into `main`; export the archive (`git archive`) for eportal.

## 2026-12-02 — EKF implemented, tested and compared

**Done**
- Package `code/ekf_localization`: simple and baseline EKF, comparison,
  noise sweep, ROS 2 node `ekf_node` → [ekf-implementation.md](knowledge/ekf-implementation.md)
- 39 tests: Jacobians, the prep worked example, gates, initializer, timing,
  a ground-truth simulation, and lab 3 numbers reproduced. The node was
  tested with `ros2 bag play` on Jazzy.
- Results for all methods on all bags → [ekf-results.md](knowledge/ekf-results.md),
  [`report/results/results.md`](../report/results/results.md)

**Decisions** → [decisions.md](decisions.md#2026-12-02--implementation):
lab 3 code copied, zero-order hold on wheel speeds, rigid-fit initialization,
noise values from the NIS sweep, fair scoring rules.

**Found**
- `velocity[k]` applies to the interval after message k.
- The mean NIS must exclude gated outliers; otherwise it is meaningless.
- Baseline EKF beats trilateration on all bags (RMSE −7 to −18 %) and
  predicts the next ranges best; the simple EKF inherits the `tag_pose` lag.

**Later the same day**
- Live plot node `live_plot` for both EKFs, trilateration, `tag_pose` and
  all four odometries (5 new tests; tested with `ros2 bag play`)
  → [code/README.md](../code/README.md)
- EKF baseline colour changed to magenta (it looked like the ticks
  odometry); `results/` regenerated.

**Next**
- ~~Write the report (formulas from `prep/`, numbers from `results/`).~~ Done, see the entry above.
- ~~Decide whether `results/` figures are committed (repo-cleanliness rule).~~ Done, see the entry above.
- If a robot session happens: measure tag height and offset (Q1, Q3),
  record with `/cmd_vel` (Q13).

## 2026-12-02 — Lab preparation

**Done**
- Study notes for the lab prep: models, Jacobians, EKF loop, covariances,
  evaluation, worked numeric example → [prep/README.md](../prep/README.md)
- Jacobians `F`, `V`, `H_i` verified against finite differences (max error 2e-9).
- Range residuals per anchor measured → [data.md](knowledge/data.md#measured-noise-2026-12-02)

**Decisions** → [decisions.md](decisions.md#2026-12-02--scope): simple + baseline,
harder optional. Proposal 0001 accepted.

**Found**
- Bags have only 1–2 static range sets, so `R` must come from residuals while moving.
- Anchors `0FB6`, `51B8` read 0.13–0.19 m short in two bags.

**Next**
- ~~Decide Q8 (copy lab 3 code)~~ Done (default), see the entry above. Q13 still open.
- ~~Implement the EKF core, both update functions and the bag runner.~~ Done, see the entry above.

## 2026-12-02 — Task analysis (with Claude)

**Done**
- Read the assignment and the lab 3 repo (`mobrob-l3-decawave`: code, docs,
  results) → [assignment.md](knowledge/assignment.md),
  [lab3-baseline.md](knowledge/lab3-baseline.md)
- Carried the lab 3 facts on data, frame and messages over →
  [data.md](knowledge/data.md)
- Drafted the EKF design (state, models, Jacobians, covariances,
  evaluation, T3 candidates) → [0001](proposals/0001-ekf-localization.md)

**Decisions** → [decisions.md](decisions.md#2026-12-02--starting-point):
bags in `data/` are the dataset; variant 3 needs a live run.

**Found**
- The bags in `data/` are byte-identical to the lab 3 bags.
- The bags have no `/cmd_vel`, so variant 3 cannot run on them.

**Next**
- ~~Decide Q8 (code reuse), Q12 (variant), Q13 (live session); accept 0001.~~ Q12 and 0001 done, see the entry above; Q8, Q13 still open.
- Implement the EKF core and the bag runner; first run on `loc_square_right`.
- Estimate `Q`/`R` (Q10) and check NIS.

## 2026-12-02 — Knowledge base set up

**Done**
- Created the knowledge base in [`docs/`](README.md) and the
  [`inbox/`](../inbox/README.md) for source documents (git-ignored).

**Next**
- ~~Record the project's goal, scope and first decisions.~~ Done, see the entry above.
