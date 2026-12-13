"""Plan a benchmark route and compare the two path publication rules."""
import argparse
import csv
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "evaluation" / "benchmark"))
import v3_planner as planner


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", choices=planner.SCENES, nargs="?", default="Stacked")
    parser.add_argument("pair", nargs="?", default="H01", choices=[f"H{i:02d}" for i in range(1, 7)])
    parser.add_argument("--edge-off", action="store_true", help="Set the support-edge weight to zero")
    parser.add_argument("--csv", type=Path, help="Output both publications in metres")
    args = parser.parse_args()
    f = planner.build(args.scene)
    start, goal = next((a, b) for case, a, b in planner.cases(f, "holdout") if case == args.pair)
    path, _ = planner.search(f, start, goal, planner.ZRISK, 0.0 if args.edge_off else 6.0)
    if not path:
        raise SystemExit("No path found")
    print(args.scene, args.pair, planner.xyz(start), "->", planner.xyz(goal))
    for retain in (True, False):
        ref = planner.publish(f, path, retain)
        metrics = planner.measures(f, path, ref, goal)
        dpe = planner.CELL * sum(math.dist(a, b) for a, b in zip(path, ref)) / len(path)
        print("{:<16} valid={}  broken edges={}  changed heights={}  mean shift={:.3f} m".format(
            "Selected layer" if retain else "Column minimum", metrics["reference_valid"],
            metrics["reference_broken_edges"], metrics["changed_layer_vertices"], dpe))
    if args.csv:
        args.csv.parent.mkdir(parents=True, exist_ok=True)
        with args.csv.open("w", encoding="utf-8", newline="") as stream:
            out = csv.writer(stream)
            out.writerow(["vertex", "x_m", "y_m", "z_selected_m", "z_minimum_m",
                          "margin_m", "edge_penalty", "exclusion_penalty"])
            for i, p in enumerate(path):
                out.writerow([i, *planner.xyz(p), planner.xyz(ref[i])[2],
                              f.edge[p], planner.rim(f, p), f.risk[p]])


if __name__ == "__main__":
    main()
