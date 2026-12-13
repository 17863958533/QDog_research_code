"""Patrol order, dwell, and the launch contract for the global cloud."""
import importlib.util
import threading
import time
import unittest
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(Path(__file__).parents[1] / "scripts"))
spec = importlib.util.spec_from_file_location(
    "qdog_patrol_under_test", Path(__file__).parents[1] / "scripts" / "patrol.py")
patrol = importlib.util.module_from_spec(spec)
spec.loader.exec_module(patrol)


class PatrolOrderTests(unittest.TestCase):
    def test_outbound_starts_at_the_robot_and_return_walks_backwards(self):
        points = [(0, 0, 0), (2, 0, 0), (4, 0, 0), (6, 0, 0)]
        outbound = patrol.forward_legs((9, 1, 0.2), points)
        self.assertEqual(outbound[0][0], (9, 1, 0.2))
        self.assertEqual([leg[1] for leg in outbound], points)
        returning = patrol.return_legs(points)
        self.assertEqual([leg[0] for leg in returning], [(6, 0, 0), (4, 0, 0), (2, 0, 0)])
        self.assertEqual(returning[-1][1], (0, 0, 0))
        self.assertNotIn(((6, 0, 0), (0, 0, 0)), returning)

    def test_height_edit_drops_a_ready_route(self):
        mission = patrol.Patrol()
        mission.add({"x": 1, "y": 2, "z": 0.1})
        mission.store_plan([[(0, 0, 0.3), (1, 2, 0.1)]])
        mission.set_height(0, 0.45)
        self.assertEqual(patrol._xyz(mission.waypoints[0]), (1, 2, 0.45))
        self.assertEqual(mission.phase, "edit")
        self.assertEqual(mission.segments, [])
        mission.set_height(0, 8)
        self.assertEqual(mission.waypoints[0]["z"], 8)

    def test_legacy_points_keep_dwell_and_the_route_terminal_is_a_stop(self):
        mission = patrol.Patrol()
        mission.add({"x": 0, "y": 0, "z": 0})
        mission.add({"x": 1, "y": 0, "z": 0, "kind": "pass"})
        mission.add({"x": 3, "y": 0, "z": 0, "kind": "pass"})
        mission.set_waypoint(1, "pass", None)
        mission.store_plan([[(9, 0, 0), (0, 0, 0)], [(0, 0, 0), (1, 0, 0)], [(1, 0, 0), (3, 0, 0)]])
        self.assertEqual([(point["kind"], point["dwell_s"]) for point in mission.start()],
                         [("stop", 2.0), ("pass", 0.0), ("stop", 2.0)])

    def test_failed_return_can_be_planned_again(self):
        mission = patrol.Patrol()
        mission.waypoints = [(0, 0, 0), (1, 0, 0)]
        mission.phase = "finished"
        mission.direction = "forward"
        mission.begin_plan("return")
        mission.fail_plan(1, "no_connected_path")
        self.assertEqual(mission.phase, "finished")
        self.assertTrue(mission.view()["can_return"])
        self.assertFalse(mission.view()["can_start"])

    def test_plan_builds_every_leg_without_publishing_until_start(self):
        published = []
        routes = []
        manager = SimpleNamespace(lock=threading.RLock(), global_lock=np.eye(4), global_lock_generation=4)
        app = SimpleNamespace(
            stack=SimpleNamespace(
                saved_maps=SimpleNamespace(manager=manager),
                say=lambda text, level="info": None,
                push=lambda: None,
            ),
            bridge=SimpleNamespace(
                pose_xyz=(8, 0, 0.3),
                stream_lock=threading.RLock(),
                cancel_requested=True,
                begin_patrol_stream=lambda: published.append(("display_started",)),
                hub=SimpleNamespace(
                    set_mission_route=lambda points: routes.append(points),
                    set_global_path=lambda points: published.append(("display", None if points is None else len(points))),
                ),
                cancel_nav=lambda: published.append(("stop",)),
            ),
        )
        session = patrol.PatrolSession(app)
        for index, point in enumerate(((0, 0, 0), (2, 0, 0), (4, 0, 0), (6, 0, 0))):
            self.assertTrue(session.command({"action": "add", "x": point[0], "y": point[1], "z": point[2]})["ok"])
            self.assertEqual(len(session.patrol.waypoints), index + 1)
        session._call_planner = lambda start, goal: (True, "", [tuple(start), tuple(goal)])
        def start_route(execution_id, points):
            published.append(("execution", execution_id, [patrol._xyz(point) for point in points]))
            return True, ""
        session._call_start = start_route
        with session.lock:
            token = session.token
            generation = session.patrol.bound_generation
        session._plan_job("forward", token, generation)
        self.assertEqual(session.patrol.phase, "ready")
        self.assertEqual(len(session.patrol.segments), 4)
        self.assertEqual(session.patrol.segments[0][0], (8, 0, 0.3))
        self.assertEqual(session.patrol.segments[-1][1], (6, 0, 0))
        self.assertFalse(any(item[0] == "execution" for item in published))
        self.assertTrue(routes)
        session._start()
        executions = [item for item in published if item[0] == "execution"]
        self.assertEqual(len(executions), 1)
        self.assertEqual(executions[0][2], [(0, 0, 0), (2, 0, 0), (4, 0, 0), (6, 0, 0)])
        self.assertEqual(session.patrol.phase, "running")
        self.assertTrue(session.blocks_single_goal())
        self.assertFalse(session.has_current_route(time.monotonic()))
        session._on_status(SimpleNamespace(execution_id="old", phase="finished", index=4, block=2, reason=""))
        self.assertEqual(session.patrol.phase, "running")
        running = SimpleNamespace(execution_id=executions[0][1], phase="running", index=0, block=1, reason="")
        session._on_status(running)
        self.assertTrue(session.has_current_route(time.monotonic()))
        self.assertFalse(session.has_current_route(time.monotonic() + 2.1))
        self.assertIn("等待运控连接", session.patrol.reason)
        app.bridge.robot_status_at = time.monotonic()
        app.bridge.robot_status = {"ok": True, "control_source": "navigation", "state": "RL",
                                   "rc_fresh": True, "controller_fresh": True}
        session._on_status(running)
        self.assertIn("等待速度反馈", session.patrol.reason)
        app.bridge.robot_status.update(velocity_age_s=0.05, applied_velocity=[0.0, 0.0, 0.0])
        session._on_status(running)
        self.assertIn("已反馈速度", session.patrol.reason)
        session._on_status(SimpleNamespace(execution_id=executions[0][1], phase="dwell", index=2, block=1,
                                           reason="", dwell_remaining=1.8))
        self.assertEqual(session.patrol.phase, "dwell")
        self.assertIn("2 秒", session.patrol.reason)
        session._on_status(SimpleNamespace(execution_id=executions[0][1], phase="finished", index=4, block=2, reason=""))
        self.assertTrue(session.view()["can_return"])
        self.assertFalse(session.blocks_single_goal())

    def test_start_rechecks_localization_generation_after_services_are_ready(self):
        manager = SimpleNamespace(lock=threading.RLock(), global_lock=np.eye(4), global_lock_generation=4)
        def ensure():
            manager.global_lock_generation += 1
            return True, ""
        app = SimpleNamespace(stack=SimpleNamespace(saved_maps=SimpleNamespace(manager=manager),
                                                     ensure_nav_for_mission=ensure), bridge=SimpleNamespace())
        session = patrol.PatrolSession(app)
        session.patrol.add({"x": 1, "y": 0, "z": 0})
        session.patrol.bound_generation = 4
        session.patrol.store_plan([[(0, 0, 0), (1, 0, 0)]])
        response = session.command({"action": "start"})
        self.assertFalse(response["ok"])
        self.assertIn("重定位已更新", response["error"])
        self.assertIsNone(session.execution_id)


class RadioStatusTests(unittest.TestCase):
    def test_control_source_and_receiver_link_are_separate_from_the_cable(self):
        self.assertEqual(patrol.control_source_label("navigation"), "导航")
        self.assertEqual(patrol.control_source_label("manual"), "手动")
        excellent = patrol.radio_link({"rc_fresh": True, "rc_reason": "healthy"}, 0.2)
        self.assertEqual((excellent["level"], excellent["label"]), ("excellent", "优秀"))
        healthy = patrol.radio_link({"rc_fresh": True, "rc_reason": "healthy"}, 0.8)
        self.assertEqual((healthy["level"], healthy["label"]), ("good", "良好"))
        weak = patrol.radio_link({"rc_fresh": True, "rc_reason": "G11 HAL read invalid"}, 0.2)
        self.assertEqual((weak["level"], weak["label"]), ("weak", "较弱"))
        lost = patrol.radio_link({"rc_fresh": False, "rc_reason": "sensor data or publisher stale"}, 0.2)
        self.assertEqual((lost["level"], lost["label"]), ("lost", "失连"))
        stale = patrol.radio_link({"rc_fresh": True, "rc_reason": "healthy"}, 3.0)
        self.assertEqual(stale["label"], "失连")
        strong = patrol.radio_link({"rc_rssi_dbm": -50, "rc_fresh": False}, 0.1)
        self.assertEqual(strong["label"], "优秀")
        fair = patrol.radio_link({"rc_rssi_dbm": -68}, 0.1)
        self.assertEqual(fair["label"], "良好")


class TaskSwitchTests(unittest.TestCase):
    def test_mapping_stops_navigation_and_starts_recording(self):
        actions = patrol.task_actions("mapping", capture=False, mission_blocking=True, mapping=True, nav=True)
        self.assertTrue(actions["stop_nav"])
        self.assertTrue(actions["halt_mission"])
        self.assertTrue(actions["begin_capture"])
        self.assertFalse(actions["start_mapping"])
        self.assertFalse(actions["end_capture"])

    def test_single_navigation_ends_recording_and_keeps_localization(self):
        actions = patrol.task_actions("single", capture=True, mission_blocking=True, mapping=True, nav=False)
        self.assertTrue(actions["end_capture"])
        self.assertTrue(actions["halt_mission"])
        self.assertFalse(actions["stop_nav"])
        self.assertFalse(actions["begin_capture"])
        self.assertFalse(actions["start_mapping"])
        self.assertTrue(actions["start_nav"])

    @unittest.skip('Requires the full QDog WebUI or hardware bringup tree')
    def test_multi_navigation_reuses_the_planner_and_refuses_an_open_map(self):
        blocked = patrol.task_actions("multi", capture=True, mapping=True, nav=True)
        self.assertEqual(blocked["error"], "建图还在进行，请先关闭建图")
        missing = patrol.task_actions("multi", capture=False, mapping=False, nav=False)
        self.assertIn("定位", missing["error"])
        self.assertIn("begin_capture", (ROOT / "qdog_ui/src/qdog_webui/scripts/webui_node.py").read_text(encoding="utf-8"))
        localize = (ROOT / "qdog_ui/src/qdog_webui/scripts/webui_node.py").read_text(encoding="utf-8")
        start = localize.split("def _localize_attempt", 1)[1].split("\n    def ", 1)[0]
        self.assertNotIn('handle("mapping"', start)
        self.assertIn("self._start_one(\"mapping\", 3.0, generation=generation)", start)
        self.assertIn("self._start_reloc_spin(generation=generation)", start)
        self.assertNotIn("relocalization_scan", start)
        ready = patrol.task_actions("multi", capture=False, mapping=True, nav=False)
        self.assertFalse(ready["error"])
        self.assertTrue(ready["start_nav"])
        self.assertTrue(ready["clear_goal"])
        self.assertFalse(ready["halt_mission"])
        self.assertFalse(ready["end_capture"])


class GlobalLaunchContractTests(unittest.TestCase):
    @unittest.skip('Requires the full QDog WebUI or hardware bringup tree')
    def test_console_navigation_gives_the_global_cloud_to_fast3d_only(self):
        script = (ROOT / "qdog_shortcut/shfiles/bringup/hardware_nav.sh").read_text(encoding="utf-8")
        self.assertIn("saved_map_topic:=/qdog/saved_map_odom", script)
        self.assertNotIn("load_pcd_en", script)
        ego = ET.parse(ROOT / "qdog_controller/src/qdog_controller/launch/ego_sim.launch").getroot()
        includes = list(ego.iter("include"))
        fast3d = next(node for node in includes if node.attrib["file"].endswith("/global_path.launch"))
        rog = next(node for node in includes if node.attrib["file"].endswith("/advanced_param_exp_rog.xml"))
        self.assertTrue(any(arg.attrib.get("name") == "saved_map_topic" for arg in fast3d.findall("arg")))
        self.assertFalse(any(arg.attrib.get("name") == "saved_map_topic" for arg in rog.findall("arg")))
        launch = ET.parse(ROOT / "qdog_navigation/stacks/global/src/fast3d_planner/launch/global_path.launch").getroot()
        params = {param.attrib["name"]: param.attrib["value"]
                  for node in launch.findall("node") for param in node.findall("param")}
        self.assertEqual(params["frame_id"], "odom")
        self.assertEqual(params["min_z"], "$(arg min_z)")
        self.assertEqual(params["max_z"], "$(arg max_z)")
        self.assertEqual(next(arg.attrib["default"] for arg in launch.findall("arg") if arg.attrib["name"] == "min_z"), "-0.3")
        self.assertEqual(next(arg.attrib["default"] for arg in launch.findall("arg") if arg.attrib["name"] == "max_z"), "2.0")
        converter = (ROOT / "qdog_navigation/stacks/global/src/fast3d_planner/src/fast3d_cloud_to_octomap.cpp").read_text(encoding="utf-8")
        self.assertNotIn("saved_map_sub_.shutdown()", converter)
        self.assertIn("saved_map_loaded_", converter)
        planner = (ROOT / "qdog_navigation/stacks/global/src/fast3d_planner/src/fast3d_path_node.cpp").read_text(encoding="utf-8")
        self.assertIn("plan_segment", planner)
        self.assertIn("segment_capture_", planner)


if __name__ == "__main__":
    unittest.main()
