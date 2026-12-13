"""Replay the two workshop simulation logs for Fig. 13 (standard library only)."""
import argparse
import csv
import json
from collections import defaultdict
from math import hypot
from pathlib import Path

DATA = Path(__file__).resolve().parent / "data"
NS = 1_000_000_000
HELD = "waypoint_held_in_truth"


def rows(filename, name):
    with (DATA / filename).open(encoding="utf-8", newline="") as f:
        return [r for r in csv.DictReader(f) if r["run"] == name]


def require(ok, message):
    if not ok:
        raise ValueError(message)


def inside(point, rectangle):
    _, x, y, _ = point
    left, right, bottom, top = rectangle
    return left <= x <= right and bottom <= y <= top


def errors(pose, goal):
    return hypot(pose[0] - goal[0], pose[1] - goal[1]), abs(pose[2] - goal[2])


def sampled_dwell(poses, goal, begin, end, rule):
    """Longest consecutive in-tolerance span on the sampled simulation clock."""
    first = None
    best = 0
    for stamp, *xyz in poses:
        if not begin <= stamp <= end:
            continue
        xy, dz = errors(xyz, goal)
        if xy <= rule["goal_xy_m"] and dz <= rule["goal_height_m"]:
            if first is None:
                first = stamp
            best = max(best, stamp - first)
        else:
            first = None
    return best / NS


def analyze(name, protocol):
    cfg = protocol["runs"][name]
    strict = protocol["runs"]["strict"]
    offset = cfg["initial_surveyed_surface_offset_m"]
    targets = protocol["requested_waypoints"]
    events = rows("events.csv", name)
    start = int(events[0]["dispatch_ns"])
    stop = int(events[-1]["terminal_ns"])
    poses = [(int(r["sim_stamp_ns"]), float(r["truth_x_m"]), float(r["truth_y_m"]),
              float(r["truth_z_m"]) - offset) for r in rows("poses.csv", name)]
    require(start <= poses[0][0] <= poses[-1][0] <= stop, "Pose outside mission")
    travel = 0.0
    for a, b in zip(poses, poses[1:]):
        require(a[0] < b[0], "Nonmonotonic pose stamps")
        travel += hypot(b[1] - a[1], b[2] - a[2])

    # The event stream can contain a terminal pose between two saved CSV samples.
    outcomes = []
    previous = start
    for i, event in enumerate(events, 1):
        begin, end = int(event["dispatch_ns"]), int(event["terminal_ns"])
        require(i == int(event["waypoint"]) and previous == begin < end,
                "Noncontiguous waypoint events")
        previous = end
        xyz = float(event["x_m"]), float(event["y_m"]), float(event["base_z_m"]) - offset
        goal = targets[i - 1]
        xy, dz = errors(xyz, goal)
        if event["terminal"] == HELD:
            require(xy <= cfg["goal_xy_m"] and dz <= cfg["goal_height_m"],
                    f"{name} W{i}: held outside terminal tolerances")
        else:
            require(i == len(events), "Dispatch after failed waypoint")
        outcomes.append(dict(waypoint=i, terminal=event["terminal"],
                             elapsed_s=(end - start) / NS, support_m=xyz[2],
                             xy_error_m=xy, height_error_m=dz,
                             strict_span_s=sampled_dwell(poses, goal, begin, end, strict)))

    # Count each nonempty plan separately. Do not connect vertices across messages.
    plans = defaultdict(list)
    for r in rows("plans.csv", name):
        i, stamp = int(r["waypoint_index"]), int(r["observed_time_ns"])
        event = events[i - 1]
        require(int(event["dispatch_ns"]) <= stamp < int(event["terminal_ns"]),
                "Plan timestamp outside leg")
        line = plans[i, stamp]
        require(len(line) == int(r["vertex_index_zero_based"]), "Missing plan vertex")
        line.append(tuple(float(r[axis + "_m"]) for axis in "xyz"))
    require({i for i, _ in plans} == set(range(1, len(events) + 1)), "Missing leg plan")
    region = protocol["feature_regions"]
    stairs = [p[3] for p in poses if inside(p, region["stairs"])]
    return dict(
        name=name, assigned=len(targets), submitted=len(events),
        held=sum(r["terminal"] == HELD for r in outcomes), outcomes=outcomes,
        elapsed_s=(stop - start) / NS, horizontal_m=travel, frames=len(poses),
        recess_samples=sum(inside(p, region["no_entry_recess"]) for p in poses),
        stair_samples=len(stairs), stair_first_m=stairs[0] if stairs else None,
        stair_last_m=stairs[-1] if stairs else None,
        strict_sampled_holds=sum(r["strict_span_s"] >= strict["goal_hold_sim_s"]
                                 for r in outcomes),
        plan_messages=len(plans), plan_vertices=sum(map(len, plans.values())))


def check(primary, strict):
    """Regression checks at the precision reported in Section IV-D."""
    for run, held, sent, frames, vertices in [(primary, 8, 8, 781, 272), (strict, 3, 4, 1262, 102)]:
        require((run["held"], run["submitted"], run["assigned"]) == (held, sent, 8),
                "Unexpected completion counts")
        require((run["frames"], run["plan_vertices"]) == (frames, vertices),
                "Unexpected sample counts")
    p = primary
    require(round(p["elapsed_s"], 2) == 109.62 and round(p["horizontal_m"], 2) == 26.49,
            "Primary duration or distance mismatch")
    require(p["stair_samples"] == 120 and p["recess_samples"] == 0, "Region count mismatch")
    require((round(p["stair_first_m"], 3), round(p["stair_last_m"], 3)) == (1.197, 0.018),
            "Stair elevation mismatch")
    xy = [r["xy_error_m"] for r in p["outcomes"]]
    require((round(min(xy), 3), round(max(xy), 3)) == (0.174, 0.354), "XY error mismatch")
    require(round(max(r["height_error_m"] for r in p["outcomes"]), 3) == 0.087,
            "Height error mismatch")
    require(p["strict_sampled_holds"] == 0, "Strict rescoring mismatch")
    w4 = strict["outcomes"][-1]
    require(w4["terminal"] == "waypoint_wall_limit" and round(w4["xy_error_m"], 3) == 0.931,
            "Strict W4 termination mismatch")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="compare with the manuscript")
    parser.add_argument("--json", action="store_true", help="print detailed numeric results")
    args = parser.parse_args()
    protocol = json.loads((DATA / "protocol.json").read_text(encoding="utf-8"))
    require(protocol["simulation_only"], "Expected simulator logs")
    primary, strict = (analyze(name, protocol) for name in ("primary", "strict"))
    if args.check:
        check(primary, strict)
    if args.json:
        print(json.dumps([primary, strict], indent=2))
        return
    for r in (primary, strict):
        print("{name}: {held}/{assigned} held, {submitted} submitted, {frames} frames,"
              " {elapsed_s:.2f} s, {horizontal_m:.2f} m horizontal".format(**r))
        print("     elapsed (s)   support (m)     XY error (m)    Z error (m)    status")
        for item in r["outcomes"]:
            print(" W{waypoint}  {elapsed_s:10.2f}   {support_m:11.3f}     {xy_error_m:12.3f}"
                  "   {height_error_m:12.3f}    {terminal}".format(**item))
    print("Primary stairs: {stair_samples} samples, {stair_first_m:.3f} to {stair_last_m:.3f} m;"
          " recess: {recess_samples} samples".format(**primary))
    print("Primary trace rescored at strict limits: {strict_sampled_holds}/{assigned}".format(**primary))


if __name__ == "__main__":
    main()
