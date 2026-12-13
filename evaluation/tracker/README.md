# Shared tracker replay

Run from the repository root with Python 3.8 or later.

```sh
python -B evaluation/tracker/check.py
```

Section IV-B compares the planners with a common velocity controller. This
check evaluates its forward speed and yaw rate at each logged reference in
the 84 archived closed-loop trials. It uses the existing waypoint index and tests only
the velocity law. Waypoint advancement, dynamics and the wheel–leg policy
are outside this check.

`command()` in [check.py](check.py) is the pure calculation extracted from
the archived trial loop in `v3_trial_core.py` (source SHA-256
`1e37a387f8d4c50e4e9be5be744aba4e4ad0811ac5d24785b47dda3fd42557a7`).
The forward limit is 0.30 m/s and the yaw limit is 0.80 rad/s. Final
position tests use the prescribed 3D goal even when the published layer
differs. The benchmark separately tests the 1 s hold.

- [Trial index](../benchmark/data/trials.csv) gives the number of published
  vertices and hashes of each source trial's `trace.csv` and `result.json`.
- [Pose samples](../benchmark/data/poses.csv.gz) give position, estimated
  support elevation and active waypoint index. Sample numbering starts at
  zero within each run.
- [commands.csv.gz](commands.csv.gz) adds the original trace sample index,
  yaw, active reference coordinates and both recorded commands. Rows join
  on `(run_id, sample)`. [goals.csv](goals.csv) contains the three target
  coordinates from each trial result, keyed by `run_id`.

The check fails on a missing sample, an invalid index or an absolute error
above 1e-10 in either command component. Only the Python standard library
is required.
