"""Transform the unexecuted map-frame route without reprojecting its height."""

import numpy as np


def remaining_route(vertices, first_pending, map_from_odom):
    """Return a copy of N-by-3 map vertices from first_pending in odometry."""
    route = np.asarray(vertices, dtype=np.float64)
    tf = np.asarray(map_from_odom, dtype=np.float64)
    if route.ndim != 2 or route.shape[1] != 3 or not np.isfinite(route).all():
        raise ValueError("Expected finite XYZ waypoints")
    if not isinstance(first_pending, (int, np.integer)) or not 0 <= first_pending <= len(route):
        raise IndexError("Pending waypoint lies outside the route")
    if tf.shape != (4, 4) or not np.isfinite(tf).all() or not np.allclose(
            tf[3], [0, 0, 0, 1], atol=1e-7, rtol=0):
        raise ValueError("Expected a homogeneous map-from-odom transform")
    rotation = tf[:3, :3]
    if (not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6, rtol=0)
            or np.linalg.det(rotation) < 0):
        raise ValueError("Rotation must be proper and orthonormal")
    # Row vectors. The inverse rigid transform is R^T (p_map - t).
    return (route[first_pending:] - tf[:3, 3]) @ rotation
