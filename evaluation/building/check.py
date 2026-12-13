"""Check Fig. 12 and Figs. S19-S20 using the archived three-story map and goal lists."""
import csv
import hashlib
import json
import math
import struct
from itertools import combinations
from pathlib import Path

DATA = Path(__file__).resolve().parent / "data"
BANDS = ((-0.10, 0.15), (2.15, 2.50), (4.46, 4.74))


def require(condition, message):
    if not condition:
        raise ValueError(message)


def rows(name):
    with (DATA / name).open(encoding="utf-8", newline="") as stream:
        yield from csv.DictReader(stream)


def cloud(metadata):
    raw = (DATA / "building.pcd").read_bytes()
    require(hashlib.sha256(raw).hexdigest() == metadata["source_sha256"]["mapping_pcd"],
            "Mapping PCD hash mismatch")
    header, payload = raw.split(b"DATA binary\n", 1)
    fields = dict(line.split(" ", 1) for line in header.decode("ascii").splitlines()
                  if line and not line.startswith("#"))
    require(fields["FIELDS"] == "x y z intensity" and fields["TYPE"] == "F F F F"
            and fields["SIZE"] == "4 4 4 4" and fields["COUNT"] == "1 1 1 1",
            "Expected four single-precision XYZI channels")
    pts = [p[:3] for p in struct.iter_unpack("<4f", payload)]
    require(len(pts) == int(fields["POINTS"]) == metadata["points"] == 74803,
            "Point count mismatch")
    require(metadata["gravity_aligned"] and metadata["voxel_m"] == 0.10,
            "Unexpected mapping settings")
    axes = list(zip(*pts))
    bounds = [fn(axis) for fn in (min, max) for axis in axes]
    require(all(abs(a - b) < 1e-5 for a, b in zip(bounds, metadata["bounds"])),
            "Map bounds mismatch")
    return pts


def separation(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1]), abs(a[2] - b[2])


def mapping(metadata):
    pts = cloud(metadata)
    poses = {int(r["frame"]): tuple(float(r[c]) for c in ("x_m", "y_m", "z_m"))
             for r in rows("keyframes.csv")}
    require(len(poses) == metadata["keyframes"] == 77, "Keyframe count mismatch")
    # Select by minimum horizontal distance subject to a 2 m vertical gap.
    candidates = ((i, j) for i, j in combinations(poses, 2)
                  if abs(poses[i][2] - poses[j][2]) >= 2.0)
    i, j = min(candidates, key=lambda ij: separation(poses[ij[0]], poses[ij[1]])[0])
    xy, dz = separation(poses[i], poses[j])
    require((round(xy, 3), round(dz, 3)) == (0.033, 2.203), "Keyframe pair mismatch")
    center = (poses[i][1] + poses[j][1]) / 2
    section_count = sum(abs(y - center) <= 0.65 for _, y, _ in pts)
    print(f"Mapping: {len(pts):,} points, {len(poses)} keyframes, {metadata['voxel_m']:.2f} m voxels")
    print(f"Frames {i} and {j}: XY {xy:.3f} m, Z {dz:.3f} m")
    print(f"Section: y = {center:.2f} +/- 0.65 m, {section_count:,} points before display limits")
    for lo, hi in BANDS:
        visible = sum(0 <= x <= 14.5 and -9.5 <= y <= -0.05 and lo <= z <= hi
                      for x, y, z in pts)
        print(f"Plan view at z in [{lo:.2f}, {hi:.2f}] m: {visible:,} points")


def missions():
    goals = {}
    for r in rows("goals.csv"):
        video, order = int(r["video"]), int(r["order"])
        frame = {4: "odom", 5: "map"}[video]
        require(r["coordinate_frame"] == frame, "Goal frame mismatch")
        goals[video, order] = tuple(float(r[f"goal_{axis}_m"]) for axis in "xyz")
    stamps = {(int(r["video"]), int(r["time_s"])) for r in rows("screen_pixels.csv")}
    require(stamps == {(4, 532), (5, 426)}, "Unexpected console timecodes")
    for video, seconds in sorted(stamps):
        label = {4: "Online (odom)", 5: "Prior map (map)"}[video]
        heights = ", ".join(f"{goals[video, k][2]:.3f}" for k in (1, 2, 3))
        print(f"{label}: target elevations [{heights}] m, video {seconds // 60:02}:{seconds % 60:02}")
    xy, dz = separation(goals[5, 2], goals[5, 3])
    require((round(xy, 3), round(dz, 3)) == (0.853, 2.199), "Prior-map target mismatch")
    print(f"Prior-map W2 to W3: XY {xy:.3f} m, Z {dz:.3f} m")


if __name__ == "__main__":
    mapping(json.loads((DATA / "map.json").read_text(encoding="utf-8")))
    missions()
