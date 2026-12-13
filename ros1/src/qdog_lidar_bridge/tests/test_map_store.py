"""Disk snapshots, frame/revision integrity, bounded accumulation, SC candidates."""
import json
from pathlib import Path
import sys
import tempfile
import unittest
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from map_store import (
    MapStore, pose_matrix, scan_context, context_candidates, structure_points,
    localization_candidates, DESCRIPTOR_VERSION,
)


def scene():
    rng = np.random.default_rng(18)
    p = rng.uniform([-6, -5, .2, 0], [8, 7, 2.8, 100], (3000, 4)).astype(np.float32)
    return p


class MapStoreTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.store = MapStore(self.temp.name)
        self.store.begin()
        self.points = scene()

    def tearDown(self):
        if self.store.db:
            self.store.db.close()
        self.temp.cleanup()

    def saved(self):
        for _ in range(3):
            self.store.ingest(self.points, np.eye(4))
        return self.store.save('静态测试')

    def test_not_enough_scans_is_not_a_valid_map(self):
        self.store.ingest(self.points, np.eye(4))
        with self.assertRaises(ValueError):
            self.store.save('one frame')

    def test_repeated_frames_do_not_grow_map(self):
        self.store.ingest(self.points, np.eye(4)); count = self.store.count
        for _ in range(8):
            self.store.ingest(self.points, np.eye(4))
        self.assertEqual(count, self.store.count)
        self.assertEqual(self.store.db.execute('PRAGMA cache_size').fetchone()[0], -4096)

    def test_nonfinite_points_not_saved(self):
        self.points[0] = [float('nan'), 0, 1, 0]
        self.points[1, 3] = float('inf')
        meta = self.saved()
        self.assertTrue(np.isfinite(self.store.cloud(meta['id'])).all())

    def test_atomic_save_and_identity(self):
        meta = self.saved()
        self.assertEqual(self.store.verify(meta['id']), meta)
        self.assertEqual(meta['frame'], 'map')
        self.assertEqual(meta['source_frame'], 'odom')
        self.assertEqual(len(self.store.list_maps()), 1)
        self.assertEqual(meta['revision'], meta['cloud_sha256'][:16])
        self.assertEqual(len(self.store.cloud(meta['id'])), meta['points'])

    def test_map_limit_and_disk_bound(self):
        self.store.MAX_POINTS = 1200
        meta = self.saved()
        self.assertEqual(meta['points'], 1200)
        self.assertTrue(meta['capped'])

    def test_display_sends_the_whole_saved_cloud_until_the_browser_budget(self):
        meta = self.saved()
        xyz, total = self.store.display_xyz(meta['id'])
        self.assertEqual(total, meta['points'])
        self.assertEqual(len(xyz), total)
        self.assertEqual(xyz.dtype, np.dtype('<f4'))
        small, same_total = self.store.display_xyz(meta['id'], 50)
        self.assertEqual(same_total, total)
        self.assertLessEqual(len(small), 50)
        self.assertGreater(total, len(small))

    def test_preview_is_bounded_and_has_actual_bounds(self):
        meta = self.saved()
        result = self.store.preview(meta['id'], 100000)
        self.assertLessEqual(len(result['points']), 4096)
        self.assertEqual(result['revision'], meta['revision'])
        self.assertTrue(result['xy_bounds'][0] < result['xy_bounds'][2])

    def test_delete_removes_cloud_and_relocalization_data(self):
        meta = self.saved()
        folder = self.store._folder(meta['id'])
        self.assertTrue((folder/'contexts.npz').is_file())
        removed = self.store.delete(meta['id'])
        self.assertEqual(removed['id'], meta['id'])
        self.assertFalse(folder.exists())
        self.assertEqual(self.store.list_maps(), [])
        with self.assertRaises(ValueError):
            self.store.delete('../'+meta['id'])

    def test_archive_preserves_files_and_refuses_selection(self):
        meta = self.saved()
        self.store.archive(meta['id'])
        self.assertEqual(self.store.list_maps(), [])
        self.assertTrue((self.store._folder(meta['id'])/'cloud.pcd').is_file())
        with self.assertRaises(ValueError):
            self.store.preview(meta['id'])

    def test_truncated_cloud_refused(self):
        meta = self.saved()
        (self.store._folder(meta['id'])/'cloud.pcd').write_bytes(b'broken')
        with self.assertRaises(ValueError):
            self.store.cloud(meta['id'])

    def test_same_size_corruption_invalidates_revision(self):
        meta = self.saved()
        p = self.store._folder(meta['id'])/'cloud.pcd'
        data = bytearray(p.read_bytes()); data[-1] ^= 1; p.write_bytes(data)
        with self.assertRaises(ValueError):
            self.store.verify(meta['id'])

    def test_no_path_traversal(self):
        for identity in ('../anything', '/etc/passwd', 'map-a', None):
            with self.assertRaises(ValueError):
                self.store.metadata(identity)

    def test_incomplete_snapshot_ignored(self):
        (Path(self.temp.name)/'map-0123456789abcdef').mkdir()
        self.assertEqual(self.store.list_maps(), [])

    def test_bad_name_refused(self):
        for name in ('', '\n', 'x'*81, None):
            with self.assertRaises(ValueError):
                self.store.save(name)

    def test_new_capture_does_not_modify_saved_version(self):
        meta = self.saved()
        self.store.begin()
        self.store.ingest(self.points+10, np.eye(4))
        self.assertEqual(self.store.verify(meta['id']), meta)

    def test_scan_context_yaw_is_candidate_only(self):
        angle = 10*2*np.pi/60
        target = scan_context(self.points, [0, 0])
        rotated = self.points.copy()
        rotated[:, :3] = rotated[:, :3] @ pose_matrix(yaw=-angle)[:3, :3].T
        candidates = context_candidates(scan_context(rotated, [0, 0]), [target])
        self.assertEqual(candidates[0]['index'], 0)
        self.assertAlmostEqual(candidates[0]['yaw'], angle, places=5)

    def test_sparse_query_has_no_automatic_match(self):
        self.assertEqual(context_candidates(np.zeros((20, 60)), [np.ones((20, 60))]), [])

    def test_saved_descriptors_record_the_structure_version(self):
        meta = self.saved()
        with np.load(self.store._folder(meta['id'])/'contexts.npz') as data:
            self.assertEqual(int(data['version'][0]), DESCRIPTOR_VERSION)
            self.assertEqual(data['descriptors'].shape[0], data['poses'].shape[0])
            self.assertGreater(data['descriptors'].shape[0], 0)

    def test_flat_ceiling_is_removed_when_walls_remain(self):
        rng = np.random.default_rng(4)
        walls = np.column_stack((rng.uniform(-4, 4, (1800, 2)), rng.uniform(.4, 2.1, 1800)))
        ceiling = np.column_stack((rng.uniform(-6, 6, (4000, 2)), rng.normal(2.8, .02, 4000)))
        kept = structure_points(np.vstack((walls, ceiling)))
        self.assertGreater(len(kept), 150)
        self.assertLess(float(kept[:, 2].max()), 2.55)

    def test_thin_ceiling_alone_is_not_structure(self):
        rng = np.random.default_rng(5)
        ceiling = np.column_stack((rng.uniform(-8, 8, (2000, 2)), rng.normal(2.8, .02, 2000)))
        self.assertEqual(len(structure_points(ceiling)), 0)

    def test_varied_tree_heights_stay(self):
        rng = np.random.default_rng(6)
        trees = np.column_stack((rng.uniform(-8, 8, (3000, 2)), rng.uniform(.4, 7., 3000)))
        kept = structure_points(trees)
        self.assertGreater(float(kept[:, 2].max()), 5.)

    def test_click_seed_is_the_heading_difference(self):
        seeds = localization_candidates(
            np.zeros((0, 4)), np.zeros((0, 20, 60)), np.zeros((10, 3)),
            [2., 0., .4], click={'x': 10., 'y': 4., 'yaw': 1.2}, live_yaw=1.2)
        self.assertEqual(len(seeds), 1)
        np.testing.assert_allclose(seeds[0]['pose'], [8., 4., 0., 0.], atol=1e-6)


if __name__ == '__main__':
    unittest.main()
