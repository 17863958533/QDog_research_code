# Six-terrain benchmark

Run from the repository root with Python 3.8 or later. All imports are from
the standard library or this directory. No robot, ROS master, network
connection, or simulator is needed for this analysis.

```sh
python -B evaluation/benchmark/reproduce.py
```

The command prints the calibration result, Tables I–IV, Tables S-I and S-II,
and the paired comparisons in Fig. S5. For individual path and trial records,
pass `--csv-dir` with an output directory. The command writes `planning.csv`
and `execution.csv` there. To verify the original inputs on Linux, run
`sha256sum -c checksums.sha256` from this directory.

## What is recomputed?

| Result | Calculation |
| --- | --- |
| Calibration | Select an edge weight from the archived five-weight sweep over 18 development pairs. Discard weights that lengthen any path by more than 25% relative to the edge-off search. Minimize mean edge exposure, then mean path stretch, then weight. |
| Table S-I | Construct the six support sets and hard exclusion masks from `v6_geometry.py` at 0.20 m resolution. |
| Table I, Fig. S5 | Run the two graph baselines and GeoNav3D on six endpoint pairs per terrain. Re-score the saved PCT global-search vertices on the common graph. For pairwise exposure counts, values within 1e-9 are ties. |
| Table II | Replay the recorded trajectories for H01 (outbound) and H03 (laterally shifted return) in each terrain. Compute goal holds, mean distance near excluded cells and the count of monitored trials with at least one contact message. |
| Tables III and S-II | Cross edge weights 0 and 6 with column-minimum and selected-layer publication. Count valid published references, measure the searched paths, and replay the corresponding closed-loop logs. |
| Table IV | Compute reuse and time ratios from the three deployment records. The pooled ratio divides summed numerators by summed denominators. These records represent individual engineering estimates, without repeated timing trials. |

The independent calibration sweep used an earlier fixture set. Its selected
weight of 6 (maximum elongation 8.3%) was frozen before the six evaluation
terrains were run. The supplied entry point reads that sweep. Running the
legacy planner's `develop` command would perform a new sweep on different
geometry.

## Path and trial definitions

- The graph comes from known geometry, independent of LiDAR reconstruction.
  The planner searches a 3D lattice with a 0.20 m vertical step bound and
  diagonal support checks. The exclusion weight is 1.5 within a 0.80 m
  neighborhood. The target support-edge margin is 0.56 m. Both exposures
  sum dimensionless penalties over vertices after the start.
- Each holdout pair produces six graph runs and one archived PCT path.
  The resulting 252 path records include four ablation configurations.
  `V3 full` is the archive name for GeoNav3D. `V2 risk/minimum`,
  `Layer only`, and `Rim only` denote neither factor, layer retention
  alone, and edge cost alone. `PCT upstream search` is the archived output
  of the point cloud tomography planner [15]. Its external optimizer is
  not executed here.
- A trial succeeds when the tracker has selected its final waypoint and
  horizontal and absolute support-height errors stay within 0.25 m for
  at least 1 s of simulation time. The recorded support elevation already
  subtracts the initial settled body offset. The last waypoint is indexed
  by the published path length in vertices minus one.
- For each consecutive pose pair, compute the 3D midpoint using estimated
  support elevation. Add the **horizontal** segment length only when any
  excluded cell center lies within 0.80 m of that midpoint. Include
  incomplete runs through termination. A short failed run may accumulate
  little distance. Interpret the metric alongside the hold count.
- The main comparison contains 48 runs (59,954 poses). The ablation reuses
  the 12 GeoNav3D runs and adds 36 others, for 84 distinct runs and 91,369
  poses. The restricted-floor terrain has no instrumented physical obstacle,
  leaving ten monitored trials per method. The trajectories come from Gazebo simulations.
  The physical QDog field sequences appear in Figs. 14–15 and S23–S24.

## Record provenance

The two planner modules are the byte-preserved sources from the frozen
six-terrain experiment. `checksums.sha256` covers them and all bundled inputs.
`reproduce.py` checks planning outputs against the archived runs and verifies
the hold classification and sample count for every trajectory.

| File under `data/` | Origin and fields |
| --- | --- |
| `development_candidates.csv` | Original development sweep, 18 pairs × 5 weights. |
| `holdout_runs.csv` | Original graph-search records, 36 pairs × 6 configurations. Historical search times are excluded from numerical comparisons. |
| `pct_paths.csv` | Original PCT path vertices. Only rows marked `holdout` enter the tables. |
| `trials.csv` | Projection of each trial's `result.json`, with run identifier and the original world, trajectory and result SHA-256 values. Contact counts are blank for unmonitored runs. |
| `poses.csv.gz` | Lossless CSV projection of 84 `trace.csv` files. Rows preserve sample order and the original elapsed time, x, y, estimated support height and waypoint index. Join to `trials.csv` on `run_id`. |
| `deployment.csv` | Reuse counts and hours transcribed from the three source profiles. The combined row is calculated at runtime. |

The file hashes in `trials.csv` identify the full laboratory archives.
The compact projections omit network configuration, process information
and unrelated telemetry. The simulator, low-level policy and acquisition
environment are outside this offline analysis.
