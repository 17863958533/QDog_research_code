"""Recompute the paired nearest-map distances in Fig. 2(b)."""

import argparse
import json
from pathlib import Path

import numpy as np


DATA = Path(__file__).resolve().parent / "data"


def read_xyz(name):
    """Read the XYZ columns of the binary float32 PCD files in this trial."""
    header = {}
    with (DATA / name).open("rb") as f:
        for line in f:
            tokens = line.decode("ascii").split()
            if not tokens or tokens[0].startswith("#"):
                continue
            header[tokens[0]] = tokens[1:]
            if tokens[0] == "DATA":
                break
        n = len(header["FIELDS"])
        if (header["DATA"] != ["binary"] or header["FIELDS"][:3] != ["x", "y", "z"]
                or header["TYPE"] != ["F"] * n or header["SIZE"] != ["4"] * n
                or header["COUNT"] != ["1"] * n):
            raise ValueError(f"Unexpected PCD format in {name}")
        rows = np.frombuffer(f.read(), dtype="<f4").reshape(int(header["POINTS"][0]), n)
    xyz = rows[:, :3].astype(np.float64)
    if not np.isfinite(xyz).all():
        raise ValueError(f"Invalid point in {name}")
    return xyz


def transform(points, matrix):
    return points @ matrix[:3, :3].T + matrix[:3, 3]


def nearest(points, reference, block=96):
    """Exact Euclidean distances from every point to its nearest reference point."""
    distances = np.empty(len(points))
    for i in range(0, len(points), block):
        delta = points[i:i + block, None, :] - reference
        squared = np.einsum("ijk,ijk->ij", delta, delta)
        distances[i:i + block] = np.sqrt(squared.min(axis=1))
    return distances


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", type=Path, help="Write paired residuals in meters")
    args = parser.parse_args()
    saved = read_xyz("registered_input.pcd")
    live = read_xyz("live_snapshot.pcd")
    odom_map = read_xyz("registered_map.pcd")
    record = json.loads((DATA / "registration.json").read_text(encoding="utf-8"))
    correction = np.array(record["saved_from_live_camera_init"])
    odom_from_saved = np.array(record["odom_from_saved_camera_init"])

    np.testing.assert_equal((len(saved), len(live)), (6131, 3009))
    np.testing.assert_allclose(odom_from_saved @ correction,
                               record["odom_from_live_camera_init"], atol=1e-6, rtol=0)
    np.testing.assert_allclose(transform(saved, odom_from_saved), odom_map,
                               atol=1.3e-6, rtol=0)

    aligned = transform(live, correction)
    before = nearest(live, saved)
    after = nearest(aligned, saved)
    pre_cm = np.quantile(before, [0.5, 0.9]) * 100
    post_cm = np.quantile(after, [0.5, 0.9]) * 100
    reduction = (1 - post_cm / pre_cm) * 100
    shift_mm = np.linalg.norm(correction[:3, 3]) * 1000
    cos_angle = (np.trace(correction[:3, :3]) - 1) / 2
    angle_deg = np.degrees(np.arccos(np.clip(cos_angle, -1, 1)))

    np.testing.assert_equal(pre_cm.round(2), [4.56, 9.18])
    np.testing.assert_equal(post_cm.round(2), [4.07, 7.60])
    np.testing.assert_equal(reduction.round(1), [10.8, 17.2])
    np.testing.assert_equal([round(float(shift_mm), 1), round(float(angle_deg), 2)], [9.2, 0.99])
    np.testing.assert_equal((record["stage"], record["candidates"], record["overlap"],
                             round(record["rms_m"] * 100, 2)), ("confirmed", 8, 1, 6.99))

    print(f"Fig. 2(b) | {len(live)} scan points, {len(saved)} map points")
    print(f"Correction: {shift_mm:.1f} mm, {angle_deg:.2f} deg")
    for label, pre, post, percent in zip(("Median", "P90"), pre_cm, post_cm, reduction):
        print(f"{label}: {pre:.2f} -> {post:.2f} cm ({percent:.1f}% decrease)")
    print(f"Recorded candidate: {record['stage']} of {record['candidates']} candidates, "
          f"structural RMS {record['rms_m'] * 100:.2f} cm, overlap {record['overlap']:.3f}")

    if args.csv:
        header = ("point_id,live_frame_x_m,live_frame_y_m,live_frame_z_m,"
                  "saved_frame_x_m,saved_frame_y_m,saved_frame_z_m,"
                  "nearest_before_m,nearest_after_m")
        rows = np.column_stack((np.arange(len(live)), live, aligned, before, after))
        np.savetxt(args.csv, rows, fmt=["%d"] + ["%.10g"] * 8, delimiter=",",
                   comments="", header=header)


if __name__ == "__main__":
    main()
