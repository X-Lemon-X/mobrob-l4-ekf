# EKF results on the lab bags (`report/results/`)

Measured 2026-12-02 with the default parameters
([ekf-implementation.md](ekf-implementation.md#parameters-configpy-chosen-2026-12-02)).
Full tables and figures: [`report/results/results.md`](../../report/results/results.md).
Sweep: [`report/results/sweep.md`](../../report/results/sweep.md).
Reproduce: `python3 -m ekf_localization.analyze ...` (see [code/README.md](../../code/README.md)).

## How it is scored
- There is no ground truth. We use three views with different errors:
  1. **Distance to `tag_pose`.** It lags 0.2–0.5 s. The simple EKF uses
     `tag_pose` itself, so its score here is partly circular.
  2. **Max distance to calibrated wheel odometry** (lab 3 cross-check).
     The EKFs use wheel velocities too, so a small value shows smoothness
     and no lag, not accuracy.
  3. **Prediction of the next range set:** the residual
     `r_i − |p − a_i|`, where `p` is each method's last position *before*
     the range set arrived. No method has used the ranges it is scored on.
     The lower limit is the range noise plus anchor biases (≈ 0.15 m).
- Every method is scored from EKF initialization on (6.0–12.0 s after the
  start).
- Odometry appears twice: with a **start fit**, aligned to the UWB fixes
  before initialization (the information an online method has), and with
  the **whole-run fit** of lab 3, which is optimistic because it uses
  `tag_pose` over the whole run.

## Results (default parameters)

| Metric [m] | Method | `5m_ret` | `square_left` | `square_right` |
|---|---|---|---|---|
| RMSE to `tag_pose` | EKF baseline (ranges) | **0.239** | 0.264 | **0.158** |
| | EKF simple (tag_pose) | 0.152* | 0.253* | 0.119* |
| | beacon LS (lab 3) | 0.257 | 0.322 | 0.179 |
| | odom calibrated, start fit | 0.254 | **0.247** | 0.290 |
| | odom calibrated, whole-run fit | 0.164 | 0.249 | 0.126 |
| max to odometry / lag [s] | EKF baseline | **0.190** / −0.20 | 0.083 / −0.15 | **0.171** / 0.00 |
| | EKF simple | 0.368 / +0.15 | **0.076** / +0.20 | 0.203 / +0.05 |
| | `tag_pose` | 0.505 / +0.20 | 0.821 / +0.50 | 0.330 / +0.25 |
| | beacon LS | 0.491 / −0.25 | 0.283 / −0.95 | 0.425 / −0.10 |
| next-range RMSE | EKF baseline | **0.176** | 0.160 | **0.173** |
| | EKF simple | 0.237 | **0.159** | 0.187 |
| | `tag_pose` | 0.235 | 0.238 | 0.195 |
| | beacon LS | 0.182 | 0.305 | 0.177 |
| | odom calibrated, start fit | 0.222 | 0.183 | 0.256 |

\* partly circular: the simple EKF is corrected by `tag_pose`.

## What the numbers show
- **The baseline EKF beats lab 3 trilateration on every bag** in RMSE to
  `tag_pose`: −7 %, −18 % and −12 %. Its max distance to odometry is also
  2.6×, 3.4× and 2.5× lower. Its lag against odometry is ≤ 0.2 s, and it
  has no 1 m jumps after measurement gaps.
- **It beats start-aligned odometry on 2 of 3 bags.** In `square_left` it
  is 0.017 m worse in RMSE to `tag_pose` but better in next-range
  prediction (0.160 vs 0.183). That bag has only 35 range sets and two
  10 s gaps.
- **Next-range prediction is the fairest test:** no method saw the scored
  ranges. The baseline is best or tied in all three bags.
- **The simple EKF inherits the `tag_pose` lag** (+0.05 to +0.20 s) and
  its outliers: max distance to odometry is 0.37 m in `5m_ret`. It predicts
  the next ranges worse than the baseline in 2 of 3 bags. This answers T3:
  the raw ranges are the better observation.
- **Lab 3 results reproduced exactly** (RMSE beacon LS 0.278 / 0.315 /
  0.200, calibrated odometry 0.188 / 0.229 / 0.142, whole run). This is
  checked by `test_lab_bags.py`.

## Filter consistency

| Bag | Filter | updates | rejected | NIS/dim | NIS inside 95 % |
|---|---|---|---|---|---|
| `5m_ret` | baseline | 196 | 14/779 | 1.14 | 92.3 % |
| `square_left` | baseline | 22 | 2/88 | 0.82 | 90.9 % |
| `square_right` | baseline | 140 | 13/554 | 1.12 | 91.4 % |
| `5m_ret` | simple | 196 | 2/392 | 0.50 | 98.5 % |
| `square_left` | simple | 22 | 4/44 | 0.18 | 90.9 % |
| `square_right` | simple | 139 | 0/278 | 0.33 | 100 % |

The baseline is close to consistent (NIS/dim 0.82–1.14). About 91–92 %
of its updates fall inside the 95 % bound. The likely cause of the
shortfall is the per-anchor range biases, which white noise does not
model. Not verified.

## Noise sweep

16 pairs per variant, averaged over the three bags
([`report/results/sweep.md`](../../report/results/sweep.md)).

- **Baseline:**
  - σ_r = 0.10 → NIS/dim 1.3–1.4, 13–17 % of ranges rejected.
  - σ_r = 0.15 → 1.02–1.07.
  - σ_r = 0.20 → 0.62–0.69.
  - σ_r = 0.30 → ≈ 0.3.
  - RMSE to `tag_pose` changes only within 0.200–0.234 m across the whole
    grid, so the result does not depend on fine tuning.
- **Wheel noise k:** larger k makes the filter follow the ranges more. Max
  distance to odometry grows from 0.15–0.20 m (k = 0.01–0.02) to
  0.25–0.36 m (k = 0.1), and next-range RMSE improves by only ≤ 0.010 m.
- **Simple:** NIS/dim is 0.14–0.68 for every pair. Smaller σ_p moves the
  EKF closer to `tag_pose` but raises its max distance to odometry (up to
  0.80 m). Because `tag_pose` errors are correlated in time, NIS can't be
  used to tune σ_p; it stays at 0.15 m.

## Known limitations (as of 2026-12-02)
- Without ground truth, "better" means better in all three views above.
  None of them is the truth.
- `square_left` has only 22 updates after initialization, so its numbers
  are less reliable.
