# Knowledge base

Everything we know and decide about lab 4 (EKF localization: fusing wheel odometry
with Decawave UWB ranging), in plain Markdown.
Code lives in [`code/`](../code/), the report in [`report/`](../report/report.md),
lab preparation notes (EKF equations) in [`prep/`](../prep/README.md),
the report and its generated results in [`report/`](../report/report.md); this folder holds explanations, plans and decisions.

## Layout

| Path | What goes there |
|---|---|
| [knowledge/](knowledge/) | Facts: how the code, tools and hardware work. Should stay true until the code changes. |
| [proposals/](proposals/) | Plans and design options that are not built yet. Each has a status. |
| [log.md](log.md) | Project log: meetings and work sessions, newest first. |
| [decisions.md](decisions.md) | Short log of decisions taken, newest first, with the reason. |
| [open-questions.md](open-questions.md) | Things we still have to decide or find out. |
| [sources.md](sources.md) | Where external information came from (documents processed from `inbox/`, links). |

## Pages

Knowledge
- [Assignment: what lab 4 asks for](knowledge/assignment.md)
- [Lab data, frame and sensors](knowledge/data.md)
- [Lab 3 code and results we build on](knowledge/lab3-baseline.md)
- [EKF implementation](knowledge/ekf-implementation.md)
- [EKF results on the lab bags](knowledge/ekf-results.md)

Preparation
- [Lab 4 prep: EKF study notes](../prep/README.md)

Proposals
- [0001 EKF localization (T1–T3)](proposals/0001-ekf-localization.md)

## Conventions

- English only.
- One topic per file. Link between pages with relative links.
- Write facts in `knowledge/`, opinions and plans in `proposals/`.
- When a proposal is accepted, set its status to `accepted`, add a line to
  `decisions.md`, and move the facts it establishes into `knowledge/` once
  the code exists.
- Dates are YYYY-MM-DD.
- Units are metres, seconds, radians; coordinate frame as in
  [data.md](knowledge/data.md#coordinate-frame).
- Question numbers continue from lab 3 (`mobrob-l3-decawave/docs/open-questions.md`),
  so Q1, Q3, Q6, Q7 mean the same thing in both repos.
- External material goes through [`inbox/`](../inbox/README.md).
