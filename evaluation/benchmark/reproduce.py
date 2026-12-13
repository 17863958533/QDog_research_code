"""Recompute manuscript tables from the frozen planner, PCT paths and pose logs."""

import argparse
import csv
import gzip
import math
from collections import defaultdict
from itertools import groupby, product
from pathlib import Path
from statistics import mean

import v3_planner as gp


INPUTS = Path(__file__).resolve().parent / "data"
SCENES = {
    "Ramp": "Two-stage ramp",
    "Stairs": "Two-flight staircase",
    "Corridor": "Offset corridor",
    "Obstacles": "Obstacle clusters",
    "Stacked": "Overlapping decks",
    "No-entry": "Restricted floor",
}
PCT = "PCT upstream search"
FULL = "V3 full"
WIDEST = "Widest-shortest"
METHODS = {
    "Distance A*": "3D distance A*",
    WIDEST: "Widest-shortest",
    PCT: "PCT global search",
    FULL: "GeoNav3D",
}
VARIANTS = {
    "V2 risk/minimum": ("Off", "Column-minimum"),
    "Layer only": ("Off", "Selected layer"),
    "Rim only": ("On", "Column-minimum"),
    FULL: ("On", "Selected layer"),
}
BETA = 6.0
CLOSED_LOOP = ("H01", "H03")
KEY = ("scene", "query", "method")


def require(condition, detail):
    if not condition:
        raise ValueError(detail)


def rows(name):
    with (INPUTS / name).open(encoding="utf-8-sig", newline="") as f:
        yield from csv.DictReader(f)


def key(row):
    return tuple(row[k] for k in KEY)


def select_weight():
    """Apply the original tie-breaks to the independent calibration sweep."""
    groups = defaultdict(dict)
    for row in rows("development_candidates.csv"):
        beta = float(row["beta"])
        q = row["scene"], row["query"]
        require(q not in groups[beta], f"Repeated calibration pair: {q}")
        groups[beta][q] = row
    choices = []
    expected = set(product(SCENES, ("D01", "D02", "D03")))
    require(set(groups) == set(gp.RIM_BETA_CANDIDATES), "Incomplete weight sweep")
    for beta, pairs in groups.items():
        require(set(pairs) == expected, f"Incomplete calibration for beta={beta}")
        stretch = [float(r["length"]) / float(r["baseline_length_m"])
                   for r in pairs.values()]
        if max(stretch) <= gp.MAX_DEV_STRETCH:
            exposure = mean(float(r["rim_exposure"]) for r in pairs.values())
            choices.append((exposure, mean(stretch), beta, max(stretch)))
    _, _, selected, maximum = min(choices)
    require(selected == BETA, "Calibration and holdout protocol disagree")
    print(f"Calibration: edge weight {selected:g}, maximum elongation {maximum-1:.1%}")


def pct_paths():
    """Read published holdout vertices in graph coordinates, in source order."""
    paths = defaultdict(list)
    for row in rows("pct_paths.csv"):
        if row["stage"] != "holdout":
            continue
        path = paths[key(row)]
        require(int(row["vertex"]) == len(path), f"Vertex order: {key(row)}")
        path.append(tuple(int(row[ax + "_cell"]) for ax in "xyz"))
    return paths


def replay_planners(fixtures):
    """Re-run the six graph configurations. Score PCT on the same graph."""
    history = list(rows("holdout_runs.csv"))
    archive = {key(r): r for r in history}
    pct = pct_paths()
    require(len(archive) == len(history) == 216 and len(pct) == 36,
            "Unexpected plan count or duplicate records")
    results = {}
    for scene, f in fixtures.items():
        for q, start, goal in gp.cases(f, "holdout"):
            for name in (*gp.METHODS, PCT):
                k = scene, q, name
                if name == PCT:
                    path = pct[k]
                    require(path[0] == start, f"PCT start mismatch: {k}")
                    metrics = gp.measures(f, path, path, goal)
                    published = path
                else:
                    metrics, _, published = gp.execution_case(
                        f, "holdout", q, start, goal, name, BETA
                    )
                    ref = archive[k]
                    for field in ("length_m", "min_rim_clearance_m", "Rb_exposure",
                                  "rim_exposure", "reference_valid"):
                        require(math.isclose(metrics[field], float(ref[field]),
                                             rel_tol=0, abs_tol=1e-9),
                                f"Frozen result differs: {k}, {field}")
                results[k] = dict(scene=scene, query=q, method=name,
                                  length_m=metrics["length_m"],
                                  exclusion=metrics["Rb_exposure"],
                                  edge=metrics["rim_exposure"],
                                  margin_m=metrics["min_rim_clearance_m"],
                                  valid=metrics["reference_valid"],
                                  vertices=len(published), goal=gp.xyz(goal))
    return results


def excluded_index(fixture):
    """Index forbidden cell centers in bins with side equal to the test radius."""
    bins = defaultdict(list)
    for cell in fixture.forbidden:
        center = tuple(x * gp.CELL for x in cell)
        bins[tuple(math.floor(x / gp.RISK_RADIUS) for x in center)].append(center)
    return bins


def near_exclusion(index, point):
    # A center at distance <= radius is in the query bin or a neighboring bin.
    i, j, k = (math.floor(v / gp.RISK_RADIUS) for v in point)
    for u in range(i - 1, i + 2):
        for v in range(j - 1, j + 2):
            for w in range(k - 1, k + 2):
                for center in index.get((u, v, w), ()):
                    if math.dist(point, center) <= gp.RISK_RADIUS:
                        return True
    return False


def trace_metrics(samples, trial, plan, index):
    """Replay the terminal hold and midpoint rule on the simulator clock."""
    previous = dwell_start = None
    elapsed = -1.0
    near_m = 0.0
    goal = plan["goal"]
    vertices = int(trial["path_vertices"])
    require(vertices == plan["vertices"], f"Published size differs: {key(trial)}")
    for count, row in enumerate(samples, 1):
        t = float(row["elapsed_sim_s"])
        p = tuple(float(row[k]) for k in ("x_m", "y_m", "estimated_support_z_m"))
        require(t >= elapsed and all(math.isfinite(x) for x in p),
                f"Invalid sample: {key(trial)} row {count}")
        elapsed = t
        if previous is not None:
            midpoint = tuple((a + b) / 2 for a, b in zip(previous, p))
            if near_exclusion(index, midpoint):
                near_m += math.dist(previous[:2], p[:2])
        previous = p
        at_goal = (int(row["path_index"]) == vertices - 1
                   and math.dist(p[:2], goal[:2]) <= 0.25
                   and abs(p[2] - goal[2]) <= 0.25)
        if not at_goal:
            dwell_start = None
        elif dwell_start is None:
            dwell_start = elapsed
    held = dwell_start is not None and elapsed - dwell_start >= 1.0
    require(held == (trial["termination"] == "goal_pose_held"),
            f"Hold status differs: {key(trial)}")
    require(count == int(trial["trace_samples"]), f"Trace length: {key(trial)}")
    contact = trial["obstacle_contact_messages"]
    return dict(zip(KEY, key(trial)), held=int(held), near_m=near_m,
                contact=int(int(contact) > 0) if contact else None,
                frames=count, elapsed_s=elapsed, error_m=math.dist(previous, goal),
                termination=trial["termination"])


def replay_traces(plans, fixtures):
    trials = {r["run_id"]: r for r in rows("trials.csv")}
    index = {s: excluded_index(f) for s, f in fixtures.items()}
    measured = {}
    with gzip.open(INPUTS / "poses.csv.gz", "rt", newline="", encoding="ascii") as f:
        for run_id, group in groupby(csv.DictReader(f), key=lambda x: x["run_id"]):
            trial = trials.pop(run_id)
            k = key(trial)
            require(k not in measured, f"Duplicate trial: {k}")
            measured[k] = trace_metrics(group, trial, plans[k], index[trial["scene"]])
    expected = set(product(SCENES, CLOSED_LOOP, (*gp.METHODS, PCT)))
    require(not trials and set(measured) == expected, "Incomplete trial matrix")
    return measured


def select(records, method, scene=None):
    return [r for (s, _, m), r in records.items()
            if method == m and (scene is None or s == scene)]


def ratio(records, field):
    return f"{sum(r[field] for r in records)}/{len(records)}"


def avg(records, field):
    return mean(r[field] for r in records)


def table(title, columns, body):
    print("\n" + title)
    for row in (columns, *body):
        print("\t".join(map(str, row)))


def report(plans, runs, fixtures):
    geom, executed, ablations, paired = [], [], [], []
    for m, title in METHODS.items():
        paths = select(plans, m)
        stats = [f"{avg(paths, field):.3f}" for field in
                 ("length_m", "exclusion", "edge", "margin_m")]
        geom.append([title, ratio(paths, "valid"), *stats])
        trials = select(runs, m)
        contacts = [r for r in trials if r["contact"] is not None]
        executed.append([title, ratio(trials, "held"), ratio(contacts, "contact"),
                         sum(r["frames"] for r in trials)])
        if m == FULL:
            continue
        ours = [plans[r["scene"], r["query"], FULL] for r in paths]
        diff = [a["exclusion"] - b["exclusion"] for a, b in zip(ours, paths)]
        lower = sum(x < -1e-9 for x in diff)
        higher = sum(x > 1e-9 for x in diff)
        paired.append([title, lower, len(diff) - lower - higher, higher,
                       f"{avg(ours,'length_m') - avg(paths,'length_m'):+.3f}",
                       f"{1 - avg(ours,'exclusion') / avg(paths,'exclusion'):.1%}"])
    table("Table I", ["Method", "Valid", "Length (m)", "Exclusion", "Edge",
                     "Min margin (m)"], geom)
    table("Fig. S5: GeoNav3D vs. baseline",
          ["Baseline", "Lower", "Equal", "Higher", "Delta length (m)", "Reduction"],
          paired)
    scene_results = []
    for s in (*SCENES, None):
        result = [SCENES.get(s, "Total")]
        for m in METHODS:
            trials = select(runs, m, s)
            result.append(f"{ratio(trials,'held')} | {avg(trials,'near_m'):.3f}")
        scene_results.append(result)
    table("Table II: held/assigned | mean near-zone travel (m)",
          ["Terrain", *METHODS.values()], scene_results)
    table("Closed-loop diagnostics",
          ["Method", "Held", "Runs with contact / monitored", "Frames"], executed)
    print("Near-zone travel reduction vs. widest-shortest: "
          f"{1 - avg(select(runs,FULL),'near_m') / avg(select(runs,WIDEST),'near_m'):.1%}")
    for m, (edge, layer) in VARIANTS.items():
        paths = select(plans, m)
        ablations.append([edge, layer, ratio(paths, "valid"),
                          *(f"{avg(paths,k):.3f}" for k in ("length_m", "exclusion", "edge")),
                          ratio(select(runs, m), "held")])
    table("Table III", ["Edge", "Layer", "Valid", "Length (m)", "Exclusion",
                        "Edge exposure", "Held"], ablations)

    profiles = list(rows("deployment.csv"))
    deployment = []
    for label, subset in [(r["profile"], [r]) for r in profiles] + [("Total", profiles)]:
        used, total, adapt, full = [sum(float(r[k]) for r in subset)
                                    for k in ("reused", "parameters", "adaptation_h", "full_h")]
        deployment.append([label, f"{used:.0f}/{total:.0f}", f"{used/total:.1%}",
                           f"{adapt:.1f}", f"{full:.1f}", f"{adapt/full:.3f}"])
    table("Table IV", ["Profile", "Reused", "Rate", "Adaptation (h)", "Full (h)",
                       "Time ratio"], deployment)
    table("Table S-I", ["Terrain", "Support", "Excluded"],
          [[SCENES[s], len(f.support), len(f.forbidden)] for s, f in fixtures.items()])
    table("Table S-II", ["Edge", "Layer", *SCENES.values()],
          [[*config, *(ratio(select(runs, m, s), "held") for s in SCENES)]
           for m, config in VARIANTS.items()])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv-dir", type=Path, help="Save per-path and per-trial metrics")
    args = parser.parse_args()
    select_weight()
    fixtures = {s: gp.build(s) for s in SCENES}
    plans = replay_planners(fixtures)
    trials = replay_traces(plans, fixtures)
    report(plans, trials, fixtures)
    if args.csv_dir:
        args.csv_dir.mkdir(parents=True, exist_ok=True)
        gp.write_csv(args.csv_dir / "planning.csv", list(plans.values()))
        gp.write_csv(args.csv_dir / "execution.csv", list(trials.values()))


if __name__ == "__main__":
    main()
