# Lab data, frame and sensors (`data/`)

The three ROS 2 bags in `data/` are byte-identical to the lab 3 bags
(`md5sum` of the `.db3` files compared on 2026-12-02). All facts below were
measured in lab 3 on 2026-11-25 and are copied from
`mobrob-l3-decawave/docs/knowledge/` (`decawave-setup.md`, `messages.md`).

## Bags

| Bag | duration [s] | msgs per topic | new range sets | 3-anchor msgs |
|---|---|---|---|---|
| `loc_5m_ret` | 57.2 | 573 | 201 (≈4.1 Hz) | 5 |
| `loc_square_left` | 34.9 | 350 | 35 (≈1.2 Hz) | 0 |
| `loc_square_right` | 31.3 | 314 | 145 (≈6.1 Hz) | 6 |

Robot `pioneer4`, recorded 2024-11-19. Source:
[lab index](https://kcir.pwr.edu.pl/~jjakubia/l15/lab_localization/).

## Topics

Each bag has exactly four topics, all at 10 Hz:

| Topic | Type | Use in the EKF |
|---|---|---|
| `/pioneer4/joint_states` | `sensor_msgs/JointState` | control input: `position` = raw 16-bit encoder counters (left, right), `velocity` = linear wheel speed in **mm/s** |
| `/pioneer4/tag_status` | `decawave_msgs/AnchorArray` | observation (variant 2): anchor positions and ranges |
| `/pioneer4/tag_pose` | `decawave_msgs/Tag` | observation (variant 1) and evaluation reference |
| `/pioneer4/odom` | `nav_msgs/Odometry` | built-in odometry, compared in T2 |

There is **no `/cmd_vel`** (checked in `metadata.yaml` on 2026-12-02).

## Coordinate frame

Global frame = the frame of the anchor coordinates in `tag_status`.
x, y horizontal, z up, metres, radians. Anchor `1419` is the origin.

| Anchor id | x [m] | y [m] | z [m] |
|---|---|---|---|
| `1419` | 0.000 | 0.000 | 1.6 |
| `0FB6` | 7.233 | 0.000 | 1.6 |
| `51B8` | -2.090 | 7.228 | 1.6 |
| `5898` | 3.760 | 9.134 | 1.6 |

All anchors are at the same height, so the tag height is poorly observable.
The filter works in 2D with a fixed tag height (lab 3 default 0.3 m, Q1).

Robot `odom` and our odometry start in their own frame with an arbitrary
origin and heading. The heading of the robot in the global frame is not
measured by any sensor. It only becomes observable once the robot moves
and the UWB positions change.

## Measurement timing and quality

- `tag_status` repeats the last range set at 10 Hz until a new one arrives.
  Only changed range sets are real measurements; repeats must be skipped,
  or the filter would count one measurement many times.
- Gaps of 1–10 s with no new ranges occur in every bag (robot drives up to
  1.85 m meanwhile). In `loc_square_left` a gap covers about one side of the
  square.
- `tag_pose` updates exactly when the range set changes. It lags 0.2–0.5 s
  behind wheel odometry and has outliers up to ~1 m right after gaps.
- `tag_pose.quality` is often 0.0 even for good positions (meaning unknown,
  Q6). `tag_pose.z` is unusable (−0.07 to 1.50 m).
- Range residuals of the lab 3 2D least-squares fix: median RMS
  0.07–0.15 m per bag. Static spread of fixes: 0.04–0.07 m.

## Measured noise (2026-12-02)

- Static data is too short for noise estimates: 1–2 new range sets before
  the robot starts moving (after 3.0–6.2 s).
- `joint_states` period 0.100 s, jitter < 1 ms. While moving: mean speed
  0.19–0.30 m/s, max 0.66 m/s, max |ω| 2.45 rad/s.
- Range residuals against the lab 3 2D LS fix (4-anchor sets, `h = 0.3`):
  std 0.05–0.13 m per anchor (true noise ≈ 1.4× larger, since the fix
  absorbs 2 dof). Anchors `0FB6` and `51B8` have a mean of −0.13 to
  −0.19 m in `loc_5m_ret` and `loc_square_right` (≈ 0 in
  `loc_square_left`). Cause not known. Per-anchor table:
  [prep §7](../../prep/README.md#7-covariance-matrices-q-and-r).

## Uncertainty fields in the messages (checked 2026-12-02)

No sensor reports a usable covariance. All EKF covariances are our own
estimates ([ekf-implementation.md](ekf-implementation.md#parameters-configpy-chosen-2026-12-02)).

- `/odom`: `pose.covariance` and `twist.covariance` are all zeros in every
  message of all three bags. In ROS, all zeros means "unknown".
- `/joint_states`: the message type has no uncertainty field.
- `tag_status`: `qf` and `distance_qf` are always 1.0.
- `tag_pose.quality`: 0.0–1.0 (mean 0.70–0.82). It is 0.0 in 17–29 % of
  messages, even when the position looks good. It is not a covariance, and
  its meaning is unknown (Q6).

## Timing of `joint_states.velocity` (2026-12-02)

- The encoder distance between messages k−1 and k matches
  `velocity[k−1]·Δt` to 0.2–0.3 mm RMS per step, and `velocity[k]·Δt`
  only to 1.8–2.8 mm (calibrated ticks, all three bags). So each velocity
  describes the interval *after* its message.
- Header stamps of all four topics are monotonic and on one clock. Bag
  receive times are 30–70 ms *earlier* than the header stamps, so the
  recorder's clock is offset; header stamps are used everywhere.
- A repeated `tag_status` set gets a new header stamp (169–372 repeats per
  bag), so repeats are found by content, not by stamp.

## Message layout (`decawave_msgs`)

Reconstructed from raw CDR bytes in lab 3; field names are guesses, the
binary layout is verified.

```
AnchorArray: std_msgs/Header header, Anchor[] anchors
Anchor:      std_msgs/Header header (frame_id = anchor id),
             float64 x, y, z, qf, distance, distance_qf
Tag:         std_msgs/Header header, float64 x, y, z, quality, int32 anchor_count
```

## Known limitations (as of 2026-12-02)
- Tag mounting height (Q1) and offset from the wheel axle centre (Q3) are
  not measured.
- No ground truth; `tag_pose` is a lagging, filtered estimate, not truth.
