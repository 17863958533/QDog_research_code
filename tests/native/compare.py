"""Feed the archived support sets, graph and margins to the C++ checker."""
from pathlib import Path
import io
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "evaluation" / "benchmark"))
import v3_planner as planner


def fixtures():
    buf = io.StringIO()
    for scene in planner.SCENES:
        f = planner.build(scene)
        print(scene, len(f.support), len(f.graph), file=buf)
        for cells in (f.support, f.graph):
            for p in sorted(cells):
                print(*p, file=buf)
        for p in sorted(f.graph):
            neighbors = {n for n, length in f.graph[p]}
            mask = sum(1 << bit for bit, (i, j, k, _) in enumerate(planner.OFFSETS)
                       if (p[0] + i, p[1] + j, p[2] + k) in neighbors)
            print(f.edge[p], planner.rim(f, p), mask, file=buf)
    return buf.getvalue().encode("ascii")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        raise SystemExit("Usage: python compare.py PATH_TO_CHECK_GRAPH")
    subprocess.run([str(Path(sys.argv[1]).resolve()), "--compare"],
                   input=fixtures(), check=True)
