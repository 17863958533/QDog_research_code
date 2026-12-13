"""Figs. S26 and S27. Ideal y=0 ground intersections in the base frame."""
import math
from pathlib import Path

import numpy as np
import yaml


ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "ros1/src/qdog_lidar_bridge/config/static_dual_lidar.yaml"
BASE_HEIGHT = .60


def optical_axis(rpy):
    # Third column of Rz(yaw) Ry(pitch) Rx(roll).
    sr, sp, sy = np.sin(rpy)
    cr, cp, cy = np.cos(rpy)
    return np.array([cy*sp*cr + sy*sr, sy*sp*cr - cy*sr, cp*cr])


def boundaries(sensor):
    x, y, z = sensor["xyz"]
    axis = optical_axis(sensor["rpy"])

    def visible(s):
        ray = np.array([s - x, -y, -BASE_HEIGHT - z])
        distance = np.linalg.norm(ray)
        cosine = axis @ ray / distance
        return (distance >= .1 and math.cos(math.radians(97)) <= cosine
                <= math.cos(math.radians(38)))

    # Bracket changes over the first 4 m, then refine each crossing.
    points = np.linspace(0., 4., 401)
    cuts = []
    for lo, hi in zip(points, points[1:]):
        left = visible(lo)
        if left == visible(hi):
            continue
        for _ in range(32):
            mid = (lo + hi) / 2
            if visible(mid) == left:
                lo = mid
            else:
                hi = mid
        cuts.append((lo + hi) / 2)
    return cuts


def main():
    config = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))
    top, bottom = config["upper"], config["lower"]
    displacement = 1000 * (np.array(bottom["xyz"]) - top["xyz"])
    elevations = [math.degrees(math.asin(optical_axis(s["rpy"])[2])) for s in (top, bottom)]
    upper, = boundaries(top)
    near, far = boundaries(bottom)
    overlap = 1000 * (far - upper)
    single = BASE_HEIGHT / math.tan(math.radians(25 + 7))
    print("Lower relative to upper (mm):", np.round(displacement, 2))
    print("Axis elevation (deg), upper and lower:", np.round(elevations, 2))
    print(f"Lower [{near:.3f}, {far:.3f}] m, upper starts at {upper:.3f} m")
    print(f"Overlap {overlap:.1f} mm, single-sensor reference {single:.3f} m")
    np.testing.assert_allclose(displacement[[0, 2]], [57.7, -99.5], atol=.05)
    np.testing.assert_allclose(elevations, [50.2, -5.5], atol=.05)
    np.testing.assert_allclose([near, far, upper], [.305, 1.191, 1.145], atol=.0005)
    np.testing.assert_allclose(overlap, 46., atol=.5)
    np.testing.assert_allclose(single, .96, atol=.005)


if __name__ == "__main__":
    main()
