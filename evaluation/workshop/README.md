# Two-level workshop mission

Section IV-D and Fig. 13 compare two independent closed-loop simulation runs of
the same eight-waypoint mission. Both source protocols mark the data as
`simulation_only`. The replay reads logged poses and dispatch events offline.
It does not start ROS or send robot commands.

From the repository root, using Python 3.8 or later and the standard library:

```sh
python evaluation/workshop/replay.py --check
python evaluation/workshop/replay.py --json
```

The first command compares the computed results with the reported values and
exits with an error on disagreement. The second returns per-waypoint measurements
and the longest sampled interval satisfying the strict limits on each leg.

| Trial | XY / height tolerance | Held / assigned | Submitted | Elapsed | Horizontal travel |
| --- | --- | ---: | ---: | ---: | ---: |
| Primary | 0.50 / 0.32 m | 8/8 | 8 | 109.62 s | 26.49 m |
| Strict | 0.25 / 0.25 m | 3/8 | 4 | 177.18 s | 12.98 m |

W4 reached its 125 s **wall-clock** limit in the strict run with a 0.931 m
horizontal residual. The W4 interval on the **simulation** clock was 124.74 s.
W5–W8 were never dispatched. Mission duration uses simulation time from W1
dispatch to the last terminal event.

## Data and calculations

- [protocol.json](data/protocol.json) contains the requested world coordinates,
  region bounds in the order xmin, xmax, ymin, ymax, and limits from each
  frozen protocol. The world-to-request transforms and initial vertical offsets
  come from the corresponding route records.
- [poses.csv](data/poses.csv) includes world-frame chassis positions in metres
  and integer simulation timestamps in nanoseconds. Each trace spans only its
  mission interval, with 781 primary and 1,262 strict samples. For Fig. 13(d),
  subtract the initial vertical offset from base height. Horizontal travel sums
  successive XY displacements. Region counts use inclusive XY bounds on sampled
  chassis centers. The primary trace has 120 stair samples from 1.197 to 0.018 m
  and no samples inside the guarded service recess.
- [events.csv](data/events.csv) preserves dispatch and terminal stamps, status
  and terminal chassis coordinates from the route records. For Fig. 13(c),
  compare the terminal XY position and offset-corrected height with the target.
  The primary horizontal errors range from 0.174 to 0.354 m and the largest
  absolute height error is 0.087 m. Fig. S22 uses W1, W3, W5, W6, W7 and W8
  from this same event stream.
- [plans.csv](data/plans.csv) contains 374 vertices for the published paths in
  Fig. 13(a,b). Group rows by run, waypoint and observation stamp before drawing
  each polyline in vertex order. Coordinates are already in the world frame.
  These vertices were exported from the archived plotting data and checked
  against the original odometry-frame messages using the saved transforms.
- [source_hashes.json](data/source_hashes.json) records SHA-256 digests of the
  source logs before column selection and of the original plotting CSV. The
  archive used the earlier figure number 35 for the workshop path comparison.

Both runs required a continuous 1 s hold. Completion counts use the recorded
controller events. The trajectory logger sampled the chassis roughly every
0.14 s, so its samples can miss a threshold crossing or terminal pose. For
offline rescoring only, the replay measures consecutive in-tolerance sample
spans within each original dispatch interval, without interpolation. The primary
trace has no 1 s sampled window under the strict rule. Re-execution changes
the handover times and subsequent states, explaining why the strict retest
and the offline rescore answer different questions.
