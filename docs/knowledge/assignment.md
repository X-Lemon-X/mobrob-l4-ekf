# Assignment: lab 4, EKF localization (`README.md`)

What the course asks for, read from the repo's [`README.md`](../../README.md)
on 2026-12-02. The plan for meeting it is in
[proposal 0001](../proposals/0001-ekf-localization.md).

## Goal
Fuse odometry (lab 2) and UWB beacon ranging (lab 3) with an Extended
Kalman Filter, and show that the fused estimate is better than either input.

## Preparation (before the lab session)
1. Motion model and observation model equations.
2. The EKF components (prediction, correction, Jacobians).
3. The framework for evaluating localization (we have one from lab 3, see
   [lab3-baseline.md](lab3-baseline.md#evaluation-framework)).
4. A plan for determining the covariance matrices `Q` and `R`.

## T1. EKF localization: pick one variant

| Variant | Control input (prediction) | Observation (correction) |
|---|---|---|
| 1 simple | `/joint_states` wheel velocities | `/tag_pose` (x, y), linear observation model |
| 2 baseline | `/joint_states` wheel velocities | ranges from `/tag_status`, nonlinear model |
| 3 harder | `/cmd_vel` | ranges from `/tag_status` |

Variant 3 cannot be run on the provided bags: they contain no `/cmd_vel`
topic, see [data.md](data.md#topics). It needs a live robot or a new
recording.

## T2. Evaluation
1. On the three provided bags, compare all methods: our EKF, our lab 3
   trilateration, our lab 2 odometry, and the built-in `/tag_pose` and
   `/odom`.
2. Verify with the bags or with experiments on a physical robot.

## T3 (optional, marked *). Compare EKF versions
Build one or more further EKF versions and compare them with the T1 one.

## Report and submission
- Repository = developed code + report in [`report/`](../../report/report.md).
- The report must contain the EKF description with formulas, and the
  evaluation results.
- Submit the code and report as `.zip` or `.tar.gz` via eportal.
- Keep the repository clean: no generated files, temporary files or
  unnecessary binaries. `data/.gitignore` already ignores `*.db3`,
  `metadata.yaml` and `*.csv`.
