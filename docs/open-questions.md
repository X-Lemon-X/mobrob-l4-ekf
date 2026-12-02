# Open questions

When a question is answered, write the answer next to it (or move it to
`decisions.md`) and update the linked proposal.

Numbers continue from lab 3. Q2, Q4 and Q5 belong to lab 3 only and are not
repeated here.

## Open

| # | Question | Default assumed in proposals | Affects |
|---|---|---|---|
| Q1 | What is the real mounting height of the tag on the robot? (from lab 3) | 0.3 m | 0001 range model |
| Q3 | Where is the tag relative to the wheel axle centre? (from lab 3) | Offset ignored (0) | 0001 observation models |
| Q6 | What does `tag_pose.quality` mean; drop low-quality samples? (from lab 3) | All samples used | 0001 variant 1, evaluation |
| Q11 | Control input from wheel velocities or from encoder ticks? | Velocities (implemented); ticks not built. Over one step they differ by only 0.2–0.3 mm | T3 |
| Q13 | Will we have a lab session with a live robot (needed for variant 3, `cmd_vel`)? | Bags only | 0001 T3, T2.2 |

## Answered

| # | Question | Answer |
|---|---|---|
| Q7 | Report authors and language? | **English; Patryk Dudziński, Jakub Staudt** (2026-12-02, copied from the lab 3 report; to be confirmed). |
| Q8 | Copy the needed lab 3 packages into `code/`, or import them? | **Copied unchanged** (2026-12-02, default; user may still override). See [decisions](decisions.md#2026-12-02--implementation). |
| Q9 | How to initialize the heading θ? | **Rigid fit of dead reckoning to UWB positions after ≥ 5 fixes spanning ≥ 1 m** (2026-12-02). See [decisions](decisions.md#2026-12-02--implementation). |
| Q10 | How to set `M` (`k`) and `R` (`σ_r`, `σ_p`)? | **σ_r = 0.15 m, σ_p = 0.15 m, k = 0.02 m^½**, from the NIS sweep (2026-12-02). See [ekf-results.md](knowledge/ekf-results.md#noise-sweep). |
| Q12 | Which T1 variant is the main result, and do we do T3? | **Both simple (variant 1) and baseline (variant 2); harder (variant 3) optional** (2026-12-02). See [decisions](decisions.md#2026-12-02--scope). |
