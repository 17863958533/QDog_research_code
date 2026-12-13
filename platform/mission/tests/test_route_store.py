"""Waypoint persistence across map selections and localization sessions."""
import json
import math
from pathlib import Path
import sys
import tempfile
import threading
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).parents[1] / "scripts"))
from patrol import Patrol, PatrolSession
from route_store import RouteStore, transform_points


class Maps:
    def __init__(self, root):
        self.root = Path(root)
        self.lock = threading.RLock()
        self.entries = {}

    def add(self, map_id, revision):
        self.entries[map_id] = {"id": map_id, "revision": revision, "name": map_id}
        self._folder(map_id).mkdir()
        return self.entries[map_id]

    def _folder(self, map_id):
        return self.root / map_id

    def metadata(self, map_id):
        return dict(self.entries[map_id])


def matrix(yaw, x, y, z):
    c, s = math.cos(yaw), math.sin(yaw)
    return [[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, z], [0, 0, 0, 1]]


class RoutePersistenceTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.maps = Maps(self.temp.name)
        self.meta = self.maps.add("map-1234567890abcdef", "revision-a")
        self.other = self.maps.add("map-1234567890abcdee", "revision-b")
        self.store = RouteStore(self.maps)
        self.manager = SimpleNamespace(lock=threading.RLock(), store=self.maps, active=self.meta,
                                       global_lock=matrix(.7, 8, -4, 2), global_lock_generation=1)
        bridge = SimpleNamespace(manager=self.manager, open=lambda: self.manager)
        self.app = SimpleNamespace(stack=SimpleNamespace(saved_maps=bridge, push=lambda: None,
                                                        say=lambda *args: None))
        self.session = self.session_new()

    def session_new(self):
        session = PatrolSession(self.app)
        session._clear_display_route = lambda: None
        session._stop_robot = lambda: None
        return session

    def command(self, **body):
        result = self.session.command(body)
        self.assertTrue(result["ok"], result)
        return result

    def save_route(self, name="巡检线"):
        for xyz in ((1, 2, .3), (3, 4, 7), (5, 6, 9)):
            self.command(action="add", **dict(zip(("x", "y", "z"), xyz)))
        self.command(action="waypoint", index=1, kind="pass", dwell_s=0)
        self.command(action="waypoint", index=2, kind="stop", dwell_s=0)
        return self.command(action="route_save", name=name)["route"]["id"]

    def test_save_reboot_relocalize_preserves_physical_points_and_types(self):
        route_id = self.save_route()
        original = [dict(point) for point in self.session.patrol.waypoints]
        canonical = self.store.load(self.meta["id"], route_id)
        self.assertEqual(canonical["frame"], "map")
        self.assertEqual([p["kind"] for p in canonical["waypoints"]], ["stop", "pass", "stop"])
        self.assertEqual([p["dwell_s"] for p in canonical["waypoints"]], [2, 0, 0])
        self.assertEqual(len(list(self.maps._folder(self.meta["id"]).glob("routes/*.tmp"))), 0)
        self.manager.global_lock = None
        self.session = self.session_new()
        self.session.map_loaded(self.meta)
        state = self.session.view()
        self.assertTrue(state["route"]["pending_alignment"])
        self.assertEqual(state["route"]["point_count"], 3)
        self.assertEqual(state["waypoints"], [])
        self.manager.global_lock = matrix(-1.2, -3, 9, -5)
        self.manager.global_lock_generation = 2
        self.session._tick(None)
        recovered = transform_points(self.session.patrol.waypoints, self.manager.global_lock)
        for a, b in zip(canonical["waypoints"], recovered):
            self.assertEqual(a["id"], b["id"])
            for key in ("x", "y", "z"):
                self.assertAlmostEqual(a[key], b[key], places=10)
        self.assertNotEqual(original[0]["x"], self.session.patrol.waypoints[0]["x"])
        self.assertEqual(self.session.patrol.bound_generation, 2)
        self.assertEqual(self.session.patrol.phase, "edit")

    def test_edit_save_as_rename_delete_keeps_map_pairing(self):
        first = self.save_route()
        self.command(action="position", index=0, x=10, y=11, z=12)
        self.assertTrue(self.session.view()["route"]["dirty"])
        second = self.command(action="route_save", name="楼梯线")["route"]["id"]
        self.assertNotEqual(first, second)
        self.command(action="route_rename", route_id=second, name="新路线名")
        self.assertEqual(self.store.load(self.meta["id"], second)["name"], "新路线名")
        self.assertEqual(self.store.list(self.other["id"]), [])
        self.command(action="route_delete", route_id=first)
        self.assertEqual(len(self.store.list(self.meta["id"])), 1)
        self.session.map_loaded(self.other)
        self.assertEqual(self.session.view()["waypoints"], [])
        self.assertFalse(self.session.view()["route"]["pending_alignment"])
        self.manager.active = self.other
        rejected = self.session.command({"action": "route_load", "map_id": self.meta["id"], "route_id": second})
        self.assertFalse(rejected["ok"])

    def test_revision_change_preserves_but_does_not_load_old_route(self):
        route_id = self.save_route()
        self.maps.entries[self.meta["id"]]["revision"] = "new-revision"
        self.assertFalse(self.store.list(self.meta["id"])[0]["revision_match"])
        with self.assertRaisesRegex(ValueError, "版本"):
            self.store.load(self.meta["id"], route_id)
        self.store.rename(self.meta["id"], route_id, "旧路线保留")
        self.assertEqual(self.store.list(self.meta["id"])[0]["name"], "旧路线保留")

    def test_new_generation_drops_preview_then_restores_canonical_draft(self):
        self.save_route()
        self.command(action="position", index=0, x=20, y=21, z=22)
        before = self.session.route_document["waypoints"][0].copy()
        self.session.patrol.store_plan([[(0, 0, 0), (20, 21, 22)]])
        self.manager.global_lock_generation += 1
        self.manager.global_lock = matrix(.3, -1, 5, 12)
        self.session._tick(None)
        self.assertEqual(self.session.patrol.segments, [])
        self.assertTrue(self.session.pending_alignment)
        self.session._tick(None)
        after = transform_points(self.session.patrol.waypoints, self.manager.global_lock)[0]
        for key in ("x", "y", "z"):
            self.assertAlmostEqual(before[key], after[key])
        self.assertTrue(self.session.route_dirty)

    def test_multiple_routes_require_selection_and_overwrite_does_not_duplicate(self):
        first = self.save_route()
        self.command(action="route_save", name="修改名称", route_id=first)
        self.assertEqual(len(self.store.list(self.meta["id"])), 1)
        self.command(action="route_save", name="第二路线")
        self.session.map_loaded(self.meta)
        self.assertIsNone(self.session.view()["route"]["id"])
        self.command(action="route_load", route_id=first)
        self.assertEqual(self.session.view()["route"]["name"], "修改名称")
        self.command(action="route_new")
        self.assertEqual(self.session.view()["waypoints"], [])
        self.assertEqual(len(self.store.list(self.meta["id"])), 2)

    @unittest.skip('Requires the full QDog WebUI or hardware bringup tree')
    def test_map_catalog_reports_paired_route_count(self):
        from test_backend import backend
        self.save_route()
        self.manager.list_maps = lambda: {"maps": [self.meta, self.other]}
        bridge = backend.SavedMapBridge(self.app)
        bridge.manager = self.manager
        counts = {item["id"]: item["route_count"] for item in bridge.list_maps()}
        self.assertEqual(counts, {self.meta["id"]: 1, self.other["id"]: 0})

    @unittest.skip('Requires the full QDog WebUI or hardware bringup tree')
    def test_map_load_command_returns_routes_and_selects_single_pair(self):
        from test_backend import backend, make_stack
        self.save_route()
        self.manager.global_lock = None
        self.manager.load = lambda map_id: self.maps.metadata(map_id)
        stack = make_stack()
        stack.app.patrol = self.session
        stack._saved_maps = lambda: SimpleNamespace(open=lambda: self.manager)
        result = stack._map_load({"map_id": self.meta["id"]})
        self.assertTrue(result["ok"])
        self.assertEqual(len(result["routes"]), 1)
        self.assertTrue(self.session.view()["route"]["pending_alignment"])

    def test_map_switch_discards_old_execution_status_and_deleted_map_forgets_selection(self):
        self.save_route()
        self.session.execution_id = "old-task"
        self.session.execution_at = 1
        self.session.patrol.phase = "running"
        self.session.map_loaded(self.meta)
        self.session._on_status(SimpleNamespace(execution_id="old-task", phase="failed", reason="late"))
        self.assertIsNone(self.session.execution_id)
        self.assertEqual(self.session.patrol.phase, "edit")
        self.session.map_deleted(self.meta["id"])
        self.assertIsNone(self.session.view()["route"]["id"])
        self.assertEqual(self.session.view()["waypoints"], [])


class WaypointSemanticsTests(unittest.TestCase):
    def test_terminal_visible_after_delete_reorder_reverse_and_return(self):
        mission = Patrol()
        for x in range(4):
            mission.add({"x": x, "y": 0, "z": x * 4})
        mission.set_waypoint(0, "pass", 0)
        mission.set_waypoint(2, "pass", 0)
        mission.remove(3)
        self.assertEqual((mission.view()["waypoints"][-1]["kind"], mission.waypoints[-1]["dwell_s"]), ("stop", 2))
        mission.reverse()
        self.assertEqual(mission.waypoints[-1]["kind"], "stop")
        mission.set_waypoint(0, "pass", 0)
        mission.phase = "finished"
        mission.begin_plan("return")
        self.assertEqual((mission.waypoints[0]["kind"], mission.waypoints[0]["dwell_s"]), ("stop", 2))

    def test_stop_zero_remains_stop_and_pass_cannot_be_terminal(self):
        mission = Patrol()
        mission.add({"x": 1, "y": 2, "z": 3})
        mission.set_waypoint(0, "stop", 0)
        mission.store_plan([[(0, 0, 0), (1, 2, 3)]])
        self.assertEqual((mission.start()[0]["kind"], mission.waypoints[0]["dwell_s"]), ("stop", 0))
        mission.phase = "edit"
        with self.assertRaises(ValueError):
            mission.set_waypoint(0, "pass", 0)


if __name__ == "__main__":
    unittest.main()
