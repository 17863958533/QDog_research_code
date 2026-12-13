"""Exercise the original edit callbacks without a ROS master."""
from pathlib import Path
import sys
import threading
import types
import unittest
from unittest.mock import MagicMock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros1/src/geonav3d_mapping/scripts"))

# Replace only the ROS transport and generated response classes.
stubs = {name: MagicMock() for name in
         ["rospy", "geometry_msgs.msg", "visualization_msgs.msg", "geonav3d_msgs.srv"]}
stubs["geonav3d_msgs.srv"].UndoMapEditResponse = types.SimpleNamespace
stubs["geonav3d_msgs.srv"].RedoMapEditResponse = types.SimpleNamespace
with patch.dict(sys.modules, stubs):
    from map_edit_manager import MapEditManager, EditOp


def changed_ratio(before, after, domain):
    """Compare occupancy and preblocked labels once per voxel, Eq. (9)."""
    if not domain:
        raise ValueError("Evaluation volume is empty")
    changes = (before[0] ^ after[0]) | (before[1] ^ after[1])
    return len(changes & domain) / len(domain)


class Edits(unittest.TestCase):
    def setUp(self):
        m = self.m = MapEditManager.__new__(MapEditManager)
        m._lock = threading.Lock()
        m._republish_all = MagicMock()
        m.added_occupied, m.removed_occupied = set(), set()
        m.added_preblocked, m.removed_preblocked = set(), set()
        m.original_voxels = frozenset({(0, 0, 0)})
        m.op_log, m.redo_stack = [], []

    def labels(self):
        m = self.m
        return ((m.original_voxels | m.added_occupied) - m.removed_occupied,
                m.added_preblocked - m.removed_preblocked)

    def test_remove_undo_redo(self):
        m = self.m
        a, b, c = (0, 0, 0), (1, 0, 0), (2, 0, 0)
        baseline = self.labels()
        for i, (kind, cells) in enumerate([
                ("remove_occupied", {a}), ("add_occupied", {b}),
                ("add_preblocked", {a, c}), ("remove_preblocked", {c})]):
            m.op_log.append(EditOp(i, kind, cells, "", "fixture"))
        m._rebuild_derived_sets()
        self.assertEqual(self.labels(), ({b}, {a}))
        self.assertEqual(changed_ratio(baseline, self.labels(), {a, b, c}), 2/3)
        for _ in range(4):
            self.assertTrue(m._handle_undo(None).success)
        self.assertFalse(m._handle_undo(None).success)
        self.assertEqual(self.labels(), baseline)
        for _ in range(4):
            self.assertTrue(m._handle_redo(None).success)
        self.assertEqual(self.labels(), ({b}, {a}))
        self.assertEqual(m.original_voxels, {a})
        self.assertEqual(m._republish_all.call_count, 8)


if __name__ == "__main__":
    unittest.main()
