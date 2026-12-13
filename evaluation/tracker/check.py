"""Replay the shared velocity law at the reference index recorded in each sample."""
import csv
import gzip
import math
from collections import Counter
from itertools import zip_longest
from pathlib import Path

HERE = Path(__file__).resolve().parent
DATA = HERE.parent / "benchmark" / "data"


def command(position, yaw, reference_xy, goal, final):
    """Return forward speed (m/s) and yaw rate (rad/s) for one control update."""
    x, y, support_z = position
    dx, dy = reference_xy[0] - x, reference_xy[1] - y
    distance = math.hypot(dx, dy)
    reached = (final and math.hypot(goal[0] - x, goal[1] - y) <= 0.25
               and abs(support_z - goal[2]) <= 0.25)
    if reached or distance <= 0.02:
        return 0.0, 0.0
    angle = math.atan2(dy, dx) - yaw
    error = math.atan2(math.sin(angle), math.cos(angle))
    yaw_rate = max(-0.80, min(0.80, 1.8 * error))
    cruise = min(0.30, max(0.10, 0.7 * distance)) if final else 0.30
    speed = cruise * math.cos(error) if abs(error) < 0.90 else 0.0
    return speed, yaw_rate


def rows(path):
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rt", newline="", encoding="ascii") as stream:
        yield from csv.DictReader(stream)


def values(row, *fields):
    return tuple(float(row[k]) for k in fields)


def main():
    trials = {r["run_id"]: r for r in rows(DATA / "trials.csv")}
    goals = {r["run_id"]: values(r, "goal_x_m", "goal_y_m", "goal_surface_z_m")
             for r in rows(HERE / "goals.csv")}
    if trials.keys() != goals.keys() or len(trials) != 84:
        raise ValueError("Incomplete trial or goal index")

    counts = Counter()
    maximum = [0.0, 0.0]
    poses = rows(DATA / "poses.csv.gz")
    commands = rows(HERE / "commands.csv.gz")
    for pose, record in zip_longest(poses, commands):
        if pose is None or record is None:
            raise ValueError("Unequal pose and command stream lengths")
        run = pose["run_id"]
        sample = counts[run]
        if record["run_id"] != run or int(record["sample"]) != sample:
            raise ValueError(f"Unmatched command at run {run}, sample {sample}")
        index = int(pose["path_index"])
        size = int(trials[run]["path_vertices"])
        if not 0 <= index < size:
            raise ValueError(f"Reference outside path at run {run}, sample {sample}")
        predicted = command(
            values(pose, "x_m", "y_m", "estimated_support_z_m"),
            float(record["yaw_rad"]), values(record, "ref_x_m", "ref_y_m"),
            goals[run], index == size - 1,
        )
        actual = values(record, "cmd_vx_m_s", "cmd_wz_rad_s")
        for axis, (a, b) in enumerate(zip(predicted, actual)):
            if not math.isclose(a, b, abs_tol=1e-10, rel_tol=0):
                raise ValueError(f"Run {run}, sample {sample}: {predicted} vs {actual}")
            maximum[axis] = max(maximum[axis], abs(a - b))
        counts[run] += 1

    if counts != {run: int(t["trace_samples"]) for run, t in trials.items()}:
        raise ValueError("Incomplete trajectory")
    print(f"Matched {sum(counts.values()):,} command pairs in {len(counts)} trials.")
    print(f"Maximum absolute differences: {maximum[0]:.3g} m/s, {maximum[1]:.3g} rad/s.")


if __name__ == "__main__":
    main()
