# GeoNav3D on QDog

**GeoNav3D: A Spatial-Traversability-Aware Multilevel 3D Navigation Framework for Wheeled Quadrupeds**

A robot on a mezzanine and a robot beneath it can have the same horizontal coordinates. GeoNav3D keeps the support height chosen by 3D search when it sends a path to the tracker. It also distinguishes a drop at the edge of a deck from a boundary drawn on an otherwise solid floor.

![QDog chassis, wheel assemblies, sensor head and assembled platform](docs/figures/qdog.png)

*Fig. 5. The QDog platform. Two front-mounted LiDARs cover the ground near the wheels and the structures farther ahead.*

[Run a route](#run-a-route) · [Research data](#data-availability) · [Code Ocean](#code-ocean) · [Results](#six-terrain-comparison) · [Paper and source index](docs/methods.md) · [ROS 1 packages](ros1/README.md) · [Source notes](NOTICE.md)

## Run a route

From the repository root, run this example with Python 3.8 or later. It uses only the standard library.

```sh
python tools/plan.py Stacked H01 --csv outputs/stacked.csv
```

The route starts at (1.0, 1.6, 0.0) m and ends on the upper deck at (3.2, 5.0, 1.4) m. The two publication rules in Fig. 4(b)–(c) use **the same search path**. The column minimum places the last vertex at 0.0 m, 1.40 m below the selected deck.

| Published height | Vertices moved | Broken edges | Mean displacement |
| --- | ---: | ---: | ---: |
| Search-selected layer | 0 | 0 | 0.000 m |
| Lowest traversable cell in each column | 33 | 1 | 0.358 m |

Each row of `stacked.csv` gives one vertex, both heights, the margin to unsupported terrain and the two penalties. Try `Obstacles H03` or add `--edge-off` to disable the support-edge term. Available scenes are `Ramp`, `Stairs`, `Corridor`, `Obstacles`, `Stacked` and `No-entry`. Each has six endpoint pairs, `H01` through `H06`.

![Shared endpoints and published reference paths for four planning methods](docs/figures/paths.png)

*Fig. 8. Forward paths through obstacle clusters, overlapping decks and restricted floor space. Dashed segments run on the lower deck.*

## Data availability

[Browse the GeoNav3D research data on Google Drive](https://drive.google.com/drive/folders/1Rk6tlJKjwBfkws2zvCYr23Nw6yMcB6u7?usp=sharing). This repository includes all the inputs needed to [reproduce the tables](#reproduce-the-tables).

## Reproduce the tables

```sh
python evaluation/benchmark/reproduce.py --csv-dir outputs
```

This command checks the archived inputs and prints Tables I–IV, S-I and S-II and the pairwise counts in Fig. S5. It writes `planning.csv` and `execution.csv`. The [benchmark notes](evaluation/benchmark/README.md) describe the fields, calibration split, contact monitoring and stopping criteria.

For the full offline checks, install NumPy and PyYAML in a Python environment. Python 3.12 was used for the release checks.

```sh
python -m pip install -r requirements.txt
python -B tools/verify.py
```

The checks read local files, run component tests and start a temporary loopback XML-RPC server for one interlock test. They send no commands to QDog. Four integration tests requiring the original WebUI or hardware startup tree are marked as skipped. The [C++17 checks](tests/native/README.md) can run separately without ROS.

## Code Ocean

Select **Reproducible Run** in the configured capsule. Open `results/tables.txt` for Tables I–IV, S-I and S-II and the comparisons in Fig. S5. The four CSV files and `workshop.json` contain the underlying measurements. See `verification.txt` and `native.txt` for the Python and C++ test logs.

To run the same checks from a GitHub checkout, install the Python dependencies above and run `bash code/run` from the repository root. The script uses `python3` by default and writes to `results/`. The native tests run when CMake, Make and a C++17 compiler are available.

### Fresh import from GitHub

1. Keep `code/run` in place. Move `docs/`, `evaluation/`, `platform/`, `ros1/`, `tests/`, `tools/`, `README.md`, `NOTICE.md` and `requirements.txt` into `code/` alongside `run`.
2. In **Environment**, select the CPU image **Python and R** (Python 3.12.8, R 4.4.2). Add `numpy==1.26.4`, `PyYAML==6.0.2` and `cmake==3.31.6` under pip3.
3. Select **Reproducible Run**. The script checks the input hashes and the record counts in all four CSV files before printing `GeoNav3D reproduction complete.`

## Six-terrain comparison

![Height-colored LiDAR surveys of the six terrains](docs/figures/terrains.png)

*Fig. S4. Independent LiDAR surveys. The experiment uses the known support geometry for planning so that all four methods see the same cells.*

| Planner | Mean path (m) | Exclusion exposure | Goals held | Near-zone travel (m) |
| --- | ---: | ---: | ---: | ---: |
| 3D distance A* | 15.787 | 14.138 | 7/12 | 8.499 |
| Widest–shortest | 16.946 | 3.780 | 12/12 | 2.512 |
| PCT global search | 16.049 | 11.294 | 11/12 | 4.101 |
| **GeoNav3D** | **16.725** | **1.504** | **12/12** | **0.824** |

Path length and cumulative exclusion exposure are means over 36 matched pairs. The last two columns describe 12 closed-loop conditions per method. Near-zone travel sums horizontal motion within 0.80 m of excluded cell centers, including motion up to early termination. Among the two planners that held all 12 goals, GeoNav3D reduced this distance by 67.2%.

The script runs 216 graph searches, scores 36 archived PCT paths and replays 91,369 poses from 84 closed-loop simulation runs. The ablation reuses the 12 GeoNav3D runs from the main comparison. Replay reads the recorded trajectories and does not rerun the PCT optimizer or vehicle dynamics.

### What changes when a term is removed?

| Edge cost | Published height | Connected references | Goals held |
| --- | --- | ---: | ---: |
| Off | Column minimum | 30/36 | 6/12 |
| Off | Selected layer | 36/36 | 8/12 |
| On | Column minimum | 30/36 | 10/12 |
| On | Selected layer | 36/36 | 12/12 |

Keeping the selected layer repairs all six disconnected deck references. With that rule fixed, adding the edge cost recovers the four failed runs in obstacle clusters and on the restricted floor. Mean edge exposure falls from 2.498 to 0.021 while mean exclusion exposure rises from 0.790 to 1.504.

## Maps and missions

The building and workshop analyses use the simulated sensor and motion records described in Supplementary Section S-II. The building console traces use screen coordinates. Workshop trajectories use recorded poses in metres.

| Record | Entry point | What to check |
| --- | --- | --- |
| [Corridor registration](evaluation/registration/README.md) | `python evaluation/registration/check.py` | Median nearest-map distance over 3,009 points, 4.56 to 4.07 cm |
| [Shared controller](evaluation/tracker/README.md) | `python evaluation/tracker/check.py` | Forward speed and yaw rate at all 91,369 recorded reference indices |
| [Three-story building](evaluation/building/README.md) | `python evaluation/building/check.py` | 74,803 points and two keyframes 0.033 m apart in plan and 2.203 m apart vertically |
| [Two-level workshop](evaluation/workshop/README.md) | `python evaluation/workshop/replay.py --check` | Primary run 8/8 held in 109.62 s. Strict repeat 3/8 held, with W4 timing out |
| [Dual-LiDAR geometry](evaluation/sensors/coverage.py) | `python evaluation/sensors/coverage.py` | Optical axes and ideal centerline overlap at a base height of 0.60 m |

![Workshop plan, vehicle trace, elevation targets and primary-run support heights](docs/figures/workshop.png)

*Fig. 13. Two-level workshop. The primary run held all eight waypoints. The strict repeat timed out at W4, before dispatch of W5–W8.*

## Physical platform

![Physical QDog on steps, paved paths and a waterfront walkway](docs/figures/field.png)

*Fig. 14. QDog operating on six indoor and outdoor surfaces.*

Figure 15 and Fig. S23 show the same six traversal sequences in Video S1. Figure S24 shows the handheld controls and outdoor task dispatch in Video S2. Figure 16 shows the navigation interface deployed on four chassis. The [deployment table](evaluation/benchmark/data/deployment.csv) groups them into three configuration profiles.

The [ROS workspace](ros1/README.md) contains both planner families, map editing, localization, sensor processing and tracking. The [platform modules](platform/README.md) cover waypoint management, map previews, command arbitration and interlocks. FAST-LIO, the EGO workspace, embedded firmware, policy weights and the complete operator console are external to this release.

See the [implementation guide](docs/methods.md) for equations, coordinate frames, figures and the distinction between the frozen experiment and the ROS integration.
