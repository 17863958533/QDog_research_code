from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from route_suffix import remaining_route


class RouteTransformTests(unittest.TestCase):
    def test_overlapping_decks(self):
        path = np.array([[0, 0, 0], [1, 2, .1], [1, 2, 1.3]])
        original = path.copy()
        tf = [[0, -1, 0, 1], [1, 0, 0, 1], [0, 0, 1, .1], [0, 0, 0, 1]]
        np.testing.assert_allclose(remaining_route(path, 1, tf), [[1, 0, 0], [1, 0, 1.2]])
        np.testing.assert_array_equal(path, original)
        self.assertEqual(remaining_route(path, 3, tf).shape, (0, 3))

    def test_invalid_request(self):
        with self.assertRaises(ValueError):
            remaining_route([[1, 2, 3]], 0, np.diag([1, 1, -1, 1]))
        with self.assertRaises(IndexError):
            remaining_route([[1, 2, 3]], -1, np.eye(4))
