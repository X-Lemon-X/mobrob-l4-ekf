# EKF results

Settings: range σ = 0.15 m, tag_pose σ = 0.15 m, wheel noise k = 0.02 m^0.5, tag height = 0.3 m, gate p = 0.99, init after 5 fixes spanning ≥ 1.0 m.

## Summary

### RMSE to `tag_pose` [m] (from EKF initialization on)

| method | loc_5m_ret | loc_square_left | loc_square_right |
|---|---|---|---|
| beacon LS (2d) | 0.257 | 0.322 | 0.179 |
| EKF baseline (ranges) | 0.239 | 0.264 | 0.158 |
| EKF simple (tag_pose) | 0.152 | 0.253 | 0.119 |
| odom (robot) [start fit] | 0.253 | 0.256 | 0.293 |
| odom (robot) [whole-run fit] | 0.195 | 0.262 | 0.139 |
| odom (ours, ticks) [start fit] | 0.292 | 0.248 | 0.296 |
| odom (ours, ticks) [whole-run fit] | 0.196 | 0.247 | 0.134 |
| odom (ours, ticks calibrated) [start fit] | 0.254 | 0.247 | 0.290 |
| odom (ours, ticks calibrated) [whole-run fit] | 0.164 | 0.249 | 0.126 |
| odom (ours, velocity) [start fit] | 0.248 | 0.252 | 0.283 |
| odom (ours, velocity) [whole-run fit] | 0.183 | 0.257 | 0.137 |

### Max distance to calibrated wheel odometry [m] / best lag [s]

| method | loc_5m_ret | loc_square_left | loc_square_right |
|---|---|---|---|
| tag_pose (built-in) | 0.505 / +0.20 | 0.821 / +0.50 | 0.330 / +0.25 |
| beacon LS (2d) | 0.491 / -0.25 | 0.283 / -0.95 | 0.425 / -0.10 |
| EKF baseline (ranges) | 0.190 / -0.20 | 0.083 / -0.15 | 0.171 / +0.00 |
| EKF simple (tag_pose) | 0.368 / +0.15 | 0.076 / +0.20 | 0.203 / +0.05 |

### RMSE of the next-range-set prediction [m]

| method | loc_5m_ret | loc_square_left | loc_square_right |
|---|---|---|---|
| tag_pose (built-in) | 0.235 | 0.238 | 0.195 |
| beacon LS (2d) | 0.182 | 0.305 | 0.177 |
| EKF baseline (ranges) | 0.176 | 0.160 | 0.173 |
| EKF simple (tag_pose) | 0.237 | 0.159 | 0.187 |
| odom (robot) [start fit] | 0.224 | 0.174 | 0.251 |
| odom (robot) [whole-run fit] | 0.202 | 0.166 | 0.184 |
| odom (ours, ticks) [start fit] | 0.269 | 0.186 | 0.253 |
| odom (ours, ticks) [whole-run fit] | 0.214 | 0.162 | 0.184 |
| odom (ours, ticks calibrated) [start fit] | 0.222 | 0.183 | 0.256 |
| odom (ours, ticks calibrated) [whole-run fit] | 0.207 | 0.165 | 0.183 |
| odom (ours, velocity) [start fit] | 0.202 | 0.171 | 0.248 |
| odom (ours, velocity) [whole-run fit] | 0.198 | 0.163 | 0.182 |

## loc_5m_ret

![trajectories](loc_5m_ret_xy.png)

![errors](loc_5m_ret_error.png)

![filter](loc_5m_ret_filter.png)

Scored from EKF initialization on (t >= 12.0 s).

### Distance to `tag_pose` [m]

`tag_pose` is not ground truth: it lags 0.2-0.5 s. The simple EKF is corrected by `tag_pose` itself, so its distance to it is partly circular.

| method | samples | mean | RMSE | median | p95 | max |
|---|---|---|---|---|---|---|
| beacon LS (2d) | 196 | 0.221 | 0.257 | 0.210 | 0.473 | 0.687 |
| EKF baseline (ranges) | 196 | 0.217 | 0.239 | 0.202 | 0.396 | 0.635 |
| EKF simple (tag_pose) | 196 | 0.127 | 0.152 | 0.108 | 0.261 | 0.520 |
| odom (robot) [start fit] | 196 | 0.225 | 0.253 | 0.219 | 0.405 | 0.664 |
| odom (robot) [whole-run fit] | 196 | 0.164 | 0.195 | 0.148 | 0.338 | 0.569 |
| odom (ours, ticks) [start fit] | 196 | 0.265 | 0.292 | 0.258 | 0.439 | 0.687 |
| odom (ours, ticks) [whole-run fit] | 196 | 0.170 | 0.196 | 0.161 | 0.336 | 0.499 |
| odom (ours, ticks calibrated) [start fit] | 196 | 0.225 | 0.254 | 0.213 | 0.427 | 0.637 |
| odom (ours, ticks calibrated) [whole-run fit] | 196 | 0.138 | 0.164 | 0.123 | 0.279 | 0.516 |
| odom (ours, velocity) [start fit] | 196 | 0.219 | 0.248 | 0.205 | 0.411 | 0.656 |
| odom (ours, velocity) [whole-run fit] | 196 | 0.152 | 0.183 | 0.138 | 0.330 | 0.577 |

### Cross-check against calibrated wheel odometry [m]

Rigid-aligned to each method; lag > 0 means the method is behind the odometry. The EKFs use wheel velocities themselves, so a low value here shows smoothness, not accuracy.

| method | samples | RMSE | p95 | max | best lag [s] | RMSE at lag |
|---|---|---|---|---|---|---|
| tag_pose (built-in) | 196 | 0.164 | 0.271 | 0.505 | +0.20 | 0.149 |
| beacon LS (2d) | 196 | 0.165 | 0.302 | 0.491 | -0.25 | 0.139 |
| EKF baseline (ranges) | 196 | 0.111 | 0.174 | 0.190 | -0.20 | 0.090 |
| EKF simple (tag_pose) | 196 | 0.106 | 0.177 | 0.368 | +0.15 | 0.089 |

### Prediction of the next range set [m]

Residual r_i - |p - a_i| with p = the method's last position before the range set arrived, so no method has used the ranges it is scored on.

| method | ranges | RMSE | median abs(r) | p95 abs(r) |
|---|---|---|---|---|
| tag_pose (built-in) | 783 | 0.235 | 0.162 | 0.453 |
| beacon LS (2d) | 783 | 0.182 | 0.128 | 0.302 |
| EKF baseline (ranges) | 779 | 0.176 | 0.138 | 0.303 |
| EKF simple (tag_pose) | 783 | 0.237 | 0.141 | 0.450 |
| odom (robot) [start fit] | 783 | 0.224 | 0.148 | 0.472 |
| odom (robot) [whole-run fit] | 783 | 0.202 | 0.132 | 0.379 |
| odom (ours, ticks) [start fit] | 783 | 0.269 | 0.164 | 0.572 |
| odom (ours, ticks) [whole-run fit] | 783 | 0.214 | 0.130 | 0.409 |
| odom (ours, ticks calibrated) [start fit] | 783 | 0.222 | 0.136 | 0.427 |
| odom (ours, ticks calibrated) [whole-run fit] | 783 | 0.207 | 0.135 | 0.388 |
| odom (ours, velocity) [start fit] | 783 | 0.202 | 0.126 | 0.389 |
| odom (ours, velocity) [whole-run fit] | 783 | 0.198 | 0.137 | 0.359 |

### Filter consistency

| filter | init at [s] | init fit residual [m] | init σθ [deg] | updates | rejected | NIS / dim | NIS inside 95 % [%] |
|---|---|---|---|---|---|---|---|
| EKF baseline (ranges) | 12.0 | 0.025 | 2.9 | 196 | 14/779 | 1.14 | 92.3 |
| EKF simple (tag_pose) | 12.0 | 0.354 | 11.8 | 196 | 2/392 | 0.50 | 98.5 |

### Gaps without a new range set

| start [s] | duration [s] | robot drove [m] |
|---|---|---|
| -0.0 | 7.8 | 0.27 |
| 7.8 | 4.0 | 1.38 |
| 15.1 | 5.0 | 0.68 |
| 25.4 | 10.0 | 0.84 |
| 40.4 | 3.0 | 0.64 |

### Lab 3 metric for reference (whole run, odometry with whole-run fit) [m]

| method | samples | mean | RMSE | median | p95 | max |
|---|---|---|---|---|---|---|
| beacon LS (2d) | 201 | 0.230 | 0.278 | 0.210 | 0.541 | 1.188 |
| odom (robot) | 201 | 0.173 | 0.217 | 0.150 | 0.386 | 1.046 |
| odom (ours, ticks) | 201 | 0.179 | 0.216 | 0.167 | 0.344 | 1.005 |
| odom (ours, ticks calibrated) | 201 | 0.147 | 0.188 | 0.126 | 0.328 | 1.012 |
| odom (ours, velocity) | 201 | 0.161 | 0.206 | 0.142 | 0.371 | 1.046 |

## loc_square_left

![trajectories](loc_square_left_xy.png)

![errors](loc_square_left_error.png)

![filter](loc_square_left_filter.png)

Scored from EKF initialization on (t >= 7.4 s).

### Distance to `tag_pose` [m]

`tag_pose` is not ground truth: it lags 0.2-0.5 s. The simple EKF is corrected by `tag_pose` itself, so its distance to it is partly circular.

| method | samples | mean | RMSE | median | p95 | max |
|---|---|---|---|---|---|---|
| beacon LS (2d) | 22 | 0.191 | 0.322 | 0.110 | 0.860 | 1.086 |
| EKF baseline (ranges) | 22 | 0.134 | 0.264 | 0.062 | 0.797 | 0.868 |
| EKF simple (tag_pose) | 22 | 0.144 | 0.253 | 0.087 | 0.704 | 0.848 |
| odom (robot) [start fit] | 22 | 0.163 | 0.256 | 0.098 | 0.717 | 0.807 |
| odom (robot) [whole-run fit] | 22 | 0.149 | 0.262 | 0.100 | 0.738 | 0.853 |
| odom (ours, ticks) [start fit] | 22 | 0.175 | 0.248 | 0.118 | 0.655 | 0.757 |
| odom (ours, ticks) [whole-run fit] | 22 | 0.140 | 0.247 | 0.079 | 0.677 | 0.830 |
| odom (ours, ticks calibrated) [start fit] | 22 | 0.170 | 0.247 | 0.112 | 0.669 | 0.754 |
| odom (ours, ticks calibrated) [whole-run fit] | 22 | 0.142 | 0.249 | 0.084 | 0.700 | 0.818 |
| odom (ours, velocity) [start fit] | 22 | 0.159 | 0.252 | 0.094 | 0.705 | 0.798 |
| odom (ours, velocity) [whole-run fit] | 22 | 0.148 | 0.257 | 0.101 | 0.715 | 0.842 |

### Cross-check against calibrated wheel odometry [m]

Rigid-aligned to each method; lag > 0 means the method is behind the odometry. The EKFs use wheel velocities themselves, so a low value here shows smoothness, not accuracy.

| method | samples | RMSE | p95 | max | best lag [s] | RMSE at lag |
|---|---|---|---|---|---|---|
| tag_pose (built-in) | 22 | 0.231 | 0.546 | 0.821 | +0.50 | 0.219 |
| beacon LS (2d) | 22 | 0.151 | 0.256 | 0.283 | -0.95 | 0.144 |
| EKF baseline (ranges) | 22 | 0.038 | 0.056 | 0.083 | -0.15 | 0.035 |
| EKF simple (tag_pose) | 22 | 0.037 | 0.062 | 0.076 | +0.20 | 0.033 |

### Prediction of the next range set [m]

Residual r_i - |p - a_i| with p = the method's last position before the range set arrived, so no method has used the ranges it is scored on.

| method | ranges | RMSE | median abs(r) | p95 abs(r) |
|---|---|---|---|---|
| tag_pose (built-in) | 92 | 0.238 | 0.059 | 0.479 |
| beacon LS (2d) | 92 | 0.305 | 0.083 | 0.664 |
| EKF baseline (ranges) | 88 | 0.160 | 0.063 | 0.343 |
| EKF simple (tag_pose) | 92 | 0.159 | 0.069 | 0.337 |
| odom (robot) [start fit] | 92 | 0.174 | 0.078 | 0.373 |
| odom (robot) [whole-run fit] | 92 | 0.166 | 0.062 | 0.362 |
| odom (ours, ticks) [start fit] | 92 | 0.186 | 0.098 | 0.401 |
| odom (ours, ticks) [whole-run fit] | 92 | 0.162 | 0.062 | 0.343 |
| odom (ours, ticks calibrated) [start fit] | 92 | 0.183 | 0.094 | 0.394 |
| odom (ours, ticks calibrated) [whole-run fit] | 92 | 0.165 | 0.059 | 0.348 |
| odom (ours, velocity) [start fit] | 92 | 0.171 | 0.076 | 0.368 |
| odom (ours, velocity) [whole-run fit] | 92 | 0.163 | 0.057 | 0.347 |

### Filter consistency

| filter | init at [s] | init fit residual [m] | init σθ [deg] | updates | rejected | NIS / dim | NIS inside 95 % [%] |
|---|---|---|---|---|---|---|---|
| EKF baseline (ranges) | 7.4 | 0.090 | 4.5 | 22 | 2/88 | 0.82 | 90.9 |
| EKF simple (tag_pose) | 7.4 | 0.101 | 5.0 | 22 | 4/44 | 0.18 | 90.9 |

### Gaps without a new range set

| start [s] | duration [s] | robot drove [m] |
|---|---|---|
| -0.0 | 1.4 | 0.00 |
| 1.4 | 5.0 | 0.53 |
| 9.4 | 10.0 | 1.85 |
| 19.4 | 10.0 | 1.71 |

### Lab 3 metric for reference (whole run, odometry with whole-run fit) [m]

| method | samples | mean | RMSE | median | p95 | max |
|---|---|---|---|---|---|---|
| beacon LS (2d) | 35 | 0.200 | 0.315 | 0.113 | 0.768 | 1.086 |
| odom (robot) | 35 | 0.158 | 0.242 | 0.105 | 0.548 | 0.853 |
| odom (ours, ticks) | 35 | 0.146 | 0.226 | 0.096 | 0.501 | 0.830 |
| odom (ours, ticks calibrated) | 35 | 0.148 | 0.229 | 0.099 | 0.515 | 0.818 |
| odom (ours, velocity) | 35 | 0.158 | 0.240 | 0.108 | 0.544 | 0.842 |

## loc_square_right

![trajectories](loc_square_right_xy.png)

![errors](loc_square_right_error.png)

![filter](loc_square_right_filter.png)

Scored from EKF initialization on (t >= 6.0 s).

### Distance to `tag_pose` [m]

`tag_pose` is not ground truth: it lags 0.2-0.5 s. The simple EKF is corrected by `tag_pose` itself, so its distance to it is partly circular.

| method | samples | mean | RMSE | median | p95 | max |
|---|---|---|---|---|---|---|
| beacon LS (2d) | 139 | 0.149 | 0.179 | 0.120 | 0.353 | 0.508 |
| EKF baseline (ranges) | 139 | 0.142 | 0.158 | 0.138 | 0.259 | 0.436 |
| EKF simple (tag_pose) | 139 | 0.101 | 0.119 | 0.090 | 0.222 | 0.339 |
| odom (robot) [start fit] | 139 | 0.283 | 0.293 | 0.284 | 0.417 | 0.439 |
| odom (robot) [whole-run fit] | 139 | 0.123 | 0.139 | 0.111 | 0.256 | 0.360 |
| odom (ours, ticks) [start fit] | 139 | 0.285 | 0.296 | 0.284 | 0.422 | 0.481 |
| odom (ours, ticks) [whole-run fit] | 139 | 0.119 | 0.134 | 0.111 | 0.234 | 0.360 |
| odom (ours, ticks calibrated) [start fit] | 139 | 0.282 | 0.290 | 0.283 | 0.376 | 0.440 |
| odom (ours, ticks calibrated) [whole-run fit] | 139 | 0.112 | 0.126 | 0.103 | 0.230 | 0.334 |
| odom (ours, velocity) [start fit] | 139 | 0.274 | 0.283 | 0.279 | 0.378 | 0.438 |
| odom (ours, velocity) [whole-run fit] | 139 | 0.121 | 0.137 | 0.109 | 0.254 | 0.361 |

### Cross-check against calibrated wheel odometry [m]

Rigid-aligned to each method; lag > 0 means the method is behind the odometry. The EKFs use wheel velocities themselves, so a low value here shows smoothness, not accuracy.

| method | samples | RMSE | p95 | max | best lag [s] | RMSE at lag |
|---|---|---|---|---|---|---|
| tag_pose (built-in) | 139 | 0.126 | 0.235 | 0.330 | +0.25 | 0.114 |
| beacon LS (2d) | 139 | 0.132 | 0.241 | 0.425 | -0.10 | 0.130 |
| EKF baseline (ranges) | 139 | 0.076 | 0.151 | 0.171 | +0.00 | 0.076 |
| EKF simple (tag_pose) | 139 | 0.058 | 0.087 | 0.203 | +0.05 | 0.056 |

### Prediction of the next range set [m]

Residual r_i - |p - a_i| with p = the method's last position before the range set arrived, so no method has used the ranges it is scored on.

| method | ranges | RMSE | median abs(r) | p95 abs(r) |
|---|---|---|---|---|
| tag_pose (built-in) | 558 | 0.195 | 0.113 | 0.401 |
| beacon LS (2d) | 558 | 0.177 | 0.120 | 0.332 |
| EKF baseline (ranges) | 554 | 0.173 | 0.120 | 0.340 |
| EKF simple (tag_pose) | 558 | 0.187 | 0.115 | 0.388 |
| odom (robot) [start fit] | 558 | 0.251 | 0.183 | 0.467 |
| odom (robot) [whole-run fit] | 558 | 0.184 | 0.112 | 0.381 |
| odom (ours, ticks) [start fit] | 558 | 0.253 | 0.189 | 0.465 |
| odom (ours, ticks) [whole-run fit] | 558 | 0.184 | 0.114 | 0.381 |
| odom (ours, ticks calibrated) [start fit] | 558 | 0.256 | 0.169 | 0.478 |
| odom (ours, ticks calibrated) [whole-run fit] | 558 | 0.183 | 0.117 | 0.370 |
| odom (ours, velocity) [start fit] | 558 | 0.248 | 0.168 | 0.463 |
| odom (ours, velocity) [whole-run fit] | 558 | 0.182 | 0.110 | 0.371 |

### Filter consistency

| filter | init at [s] | init fit residual [m] | init σθ [deg] | updates | rejected | NIS / dim | NIS inside 95 % [%] |
|---|---|---|---|---|---|---|---|
| EKF baseline (ranges) | 6.0 | 0.048 | 2.9 | 140 | 13/554 | 1.12 | 91.4 |
| EKF simple (tag_pose) | 6.0 | 0.269 | 13.1 | 139 | 0/278 | 0.33 | 100.0 |

### Gaps without a new range set

| start [s] | duration [s] | robot drove [m] |
|---|---|---|
| 0.0 | 1.8 | 0.00 |
| 1.8 | 4.0 | 1.04 |
| 8.8 | 2.0 | 0.54 |
| 15.2 | 1.0 | 0.40 |
| 19.7 | 1.0 | 0.23 |

### Lab 3 metric for reference (whole run, odometry with whole-run fit) [m]

| method | samples | mean | RMSE | median | p95 | max |
|---|---|---|---|---|---|---|
| beacon LS (2d) | 144 | 0.159 | 0.200 | 0.122 | 0.375 | 0.779 |
| odom (robot) | 144 | 0.131 | 0.154 | 0.114 | 0.275 | 0.584 |
| odom (ours, ticks) | 144 | 0.127 | 0.149 | 0.112 | 0.274 | 0.556 |
| odom (ours, ticks calibrated) | 144 | 0.120 | 0.142 | 0.105 | 0.248 | 0.580 |
| odom (ours, velocity) | 144 | 0.130 | 0.153 | 0.111 | 0.267 | 0.607 |
