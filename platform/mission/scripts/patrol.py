"""Route editing and previews for the Fast3D patrol executor.

The dog is not assumed to be standing on the first waypoint. The outbound
route is current pose, then waypoint 1, 2, ... N. After N the patrol stops.
A return trip walks N-1 ... 1 and never shortcuts from N back to 1.
"""
import math
import threading
import time
import uuid


def control_source_label(source):
    if source == "navigation":
        return "导航"
    if source == "manual":
        return "手动"
    return "未知"


def _link(level, label, detail):
    return {"level": level, "label": label, "detail": detail}


def radio_link(status, age_s):
    """Receiver link as reported by the 3576 gateway.

    The 144-network port on the motion computer is a cable to the receiver.
    Its ethernet counters do not measure the radio between the handset and the receiver.
    Levels are 优秀, 良好, 较弱, 失连.
    """
    if not isinstance(status, dict) or status.get("gateway_connected") is False or not status:
        return _link("lost", "失连", "运控电脑没有遥控状态")
    if age_s is None or age_s > 1.5:
        return _link("lost", "失连", "遥控状态过期")
    rssi = status.get("rc_rssi_dbm", status.get("rssi_dbm"))
    if isinstance(rssi, (int, float)) and math.isfinite(rssi):
        if rssi >= -55:
            return _link("excellent", "优秀", "接收机电平 %.0f dBm" % rssi)
        if rssi >= -70:
            return _link("good", "良好", "接收机电平 %.0f dBm" % rssi)
        if rssi >= -82:
            return _link("weak", "较弱", "接收机电平 %.0f dBm" % rssi)
        return _link("lost", "失连", "接收机电平 %.0f dBm" % rssi)
    quality = status.get("link_quality")
    if isinstance(quality, (int, float)) and math.isfinite(quality):
        if quality >= 85:
            return _link("excellent", "优秀", "链路质量 %.0f" % quality)
        if quality >= 65:
            return _link("good", "良好", "链路质量 %.0f" % quality)
        if quality >= 40:
            return _link("weak", "较弱", "链路质量 %.0f" % quality)
        return _link("lost", "失连", "链路质量 %.0f" % quality)
    reason = str(status.get("rc_reason") or "")
    fresh = status.get("rc_fresh") is True
    if fresh and reason in ("", "healthy"):
        if age_s <= 0.35:
            return _link("excellent", "优秀", "接收机数据连续且新鲜")
        return _link("good", "良好", "接收机数据正常")
    if fresh:
        return _link("weak", "较弱", reason or "遥控数据不稳定")
    return _link("lost", "失连", reason or "遥控数据不新鲜")


def task_actions(target, capture=False, mission_blocking=False, mapping=False, nav=False):
    """What has to change when a task starts. FAST-LIO is shared and is not a second planner."""
    if target == "mapping":
        return {
            "stop_nav": True,
            "halt_mission": bool(mission_blocking),
            "end_capture": False,
            "begin_capture": True,
            "start_mapping": not mapping,
            "record": True,
            "start_nav": False,
            "clear_goal": True,
            "error": "",
        }
    if target == "single":
        return {
            "stop_nav": False,
            "halt_mission": bool(mission_blocking),
            "end_capture": bool(capture),
            "begin_capture": False,
            "start_mapping": not mapping,
            "record": False,
            "start_nav": not nav,
            "clear_goal": False,
            "error": "",
        }
    if target == "multi":
        if capture:
            return {"error": "建图还在进行，请先关闭建图"}
        if not mapping:
            return {"error": "定位没在运行，请先完成重定位"}
        return {
            "stop_nav": False,
            "halt_mission": False,
            "end_capture": False,
            "begin_capture": False,
            "start_mapping": False,
            "record": False,
            "start_nav": not nav,
            "clear_goal": True,
            "error": "",
        }
    return {"error": "未知任务"}


DWELL_S = 2.0
MAX_POINTS = 32
BUSY_PHASES = ("planning", "running", "dwell", "stopping")
PLAN_SERVICE = "/fast3d_path_node/plan_segment"
START_SERVICE = "/fast3d_path_node/start_patrol"

REASONS = {
    "map_not_ready": "全局栅格还没准备好",
    "start_not_traversable": "起点附近没有可走的格子",
    "goal_not_traversable": "这个导航点附近没有可走的格子",
    "no_connected_path": "这两点之间没有连通的路",
    "search_budget_exceeded": "这一段搜索超时",
    "iteration_limit": "这一段太长，搜索没有搜完",
    "busy": "全局规划正在算另一条路",
    "invalid_point": "导航点坐标不对",
    "service_unavailable": "全局规划程序还没准备好，请重新启动导航",
    "odom_unavailable": "定位数据已中断",
    "drive_unavailable": "等待遥控器导航档、强化学习运控和 3576 实时反馈",
    "route_point_snap": "可通行落点距所选点超过 0.35 m，请重新选点",
    "no_route_progress": "20 秒内没有沿当前路线前进，请检查局部规划和障碍物",
    "invalid_route": "导航点或停留设置无效",
    "stop_unconfirmed": "路径已清除，未收到机体停稳和运控零速回执",
}


def _xyz(point):
    if isinstance(point, dict):
        values = (point.get("x"), point.get("y"), point.get("z"))
    else:
        values = tuple(point)[:3]
    if len(values) != 3:
        raise ValueError("导航点坐标不对")
    out = tuple(float(value) for value in values)
    if not all(math.isfinite(value) for value in out):
        raise ValueError("导航点坐标不对")
    return out


def waypoint(point):
    x, y, z = _xyz(point)
    options = point if isinstance(point, dict) else {}
    kind = options.get("kind", "stop")
    dwell = options.get("dwell_s")
    if kind not in ("pass", "stop"):
        raise ValueError("导航点类型只能是任务点或途径点")
    if dwell is not None:
        try:
            dwell = float(dwell)
        except (ValueError, TypeError):
            raise ValueError("停留时间须在 0 至 120 秒之间")
        if not math.isfinite(dwell) or not 0 <= dwell <= 120:
            raise ValueError("停留时间须在 0 至 120 秒之间")
    return {"id": options.get("id") or "point-" + uuid.uuid4().hex[:16],
            "x": x, "y": y, "z": z, "kind": kind,
            "dwell_s": 0.0 if kind == "pass" else DWELL_S if dwell is None else dwell}


def forward_legs(start, waypoints):
    """Robot position, then each patrol point in order."""
    chain = [_xyz(start)] + [_xyz(point) for point in waypoints]
    if len(chain) < 2:
        raise ValueError("先添加导航点")
    return [(chain[i], chain[i + 1]) for i in range(len(chain) - 1)]


def return_legs(waypoints):
    """Walk the patrol points backwards, one adjacent leg at a time."""
    chain = [_xyz(point) for point in waypoints]
    if len(chain) < 2:
        raise ValueError("至少两个导航点才能原路返回")
    chain.reverse()
    return [(chain[i], chain[i + 1]) for i in range(len(chain) - 1)]


def concatenate(segments):
    points = []
    for segment in segments:
        if not segment:
            continue
        if points and _xyz(points[-1]) == _xyz(segment[0]):
            points.extend(segment[1:])
        else:
            points.extend(segment)
    return [_xyz(point) for point in points]


class Patrol(object):
    def __init__(self):
        self.waypoints = []
        self.segments = []
        self.phase = "edit"
        self.direction = "forward"
        self.index = 0
        self.reason = ""
        self.bound_generation = None
        self.dwell_remaining = 0.0

    def terminal_stop(self, index=-1):
        if not self.waypoints:
            return
        point = waypoint(self.waypoints[index])
        if point["kind"] == "pass":
            point.update(kind="stop", dwell_s=DWELL_S)
        self.waypoints[index] = point

    def blocks_single_goal(self):
        return self.phase == "ready" or self.phase in BUSY_PHASES

    def clear_route(self):
        self.segments = []
        self.index = 0
        self.dwell_remaining = 0.0
        if self.phase != "planning":
            self.phase = "edit"
            self.direction = "forward"

    def reset_for_generation(self):
        self.waypoints = []
        self.segments = []
        self.phase = "edit"
        self.direction = "forward"
        self.index = 0
        self.reason = ""
        self.bound_generation = None
        self.dwell_remaining = 0.0

    def _target_index(self):
        if self.direction == "return":
            return len(self.waypoints) - 2 - self.index
        return self.index

    def target_number(self):
        if self.phase not in ("ready", "running", "dwell") or not self.segments:
            return None
        if not self.waypoints:
            return None
        index = self._target_index()
        if index < 0 or index >= len(self.waypoints):
            return None
        return index + 1

    def current_badge(self):
        if self.phase == "finished" and self.waypoints:
            return len(self.waypoints) - 1 if self.direction == "forward" else 0
        if self.phase in ("ready", "running", "dwell") and self.segments:
            return self._target_index()
        return -1

    def running_reason(self):
        number = self.target_number()
        total = len(self.segments)
        if self.direction == "return":
            return "返回第 %s 个导航点（%d/%d 段）" % (number, self.index + 1, total)
        return "前往第 %s 个导航点（%d/%d 段）" % (number, self.index + 1, total)

    def add(self, point):
        if self.phase in BUSY_PHASES:
            raise ValueError("任务进行中，先停止再改导航点")
        if len(self.waypoints) >= MAX_POINTS:
            raise ValueError("导航点最多 %d 个" % MAX_POINTS)
        self.waypoints.append(waypoint(point))
        self.terminal_stop()
        self.clear_route()
        self.reason = "已添加第 %d 个导航点" % len(self.waypoints)

    def remove(self, index):
        if self.phase in BUSY_PHASES:
            raise ValueError("任务进行中，先停止再改导航点")
        if index < 0 or index >= len(self.waypoints):
            raise ValueError("没有这个导航点")
        del self.waypoints[index]
        self.terminal_stop()
        self.clear_route()
        self.reason = "已删除导航点"

    def move(self, index, delta):
        if self.phase in BUSY_PHASES:
            raise ValueError("任务进行中，先停止再改导航点")
        other = index + delta
        if index < 0 or other < 0 or index >= len(self.waypoints) or other >= len(self.waypoints):
            raise ValueError("导航点不能再移动")
        self.waypoints[index], self.waypoints[other] = self.waypoints[other], self.waypoints[index]
        self.terminal_stop()
        self.clear_route()
        self.reason = "已调整导航点顺序"

    def set_height(self, index, z):
        if self.phase in BUSY_PHASES:
            raise ValueError("任务进行中，先停止再改高度")
        if index < 0 or index >= len(self.waypoints):
            raise ValueError("没有这个导航点")
        height = float(z)
        if not math.isfinite(height):
            raise ValueError("高度必须是有效数字")
        self.waypoints[index] = waypoint(dict(waypoint(self.waypoints[index]), z=height))
        self.clear_route()
        self.reason = "第 %d 个点高度 %.2f m，请重新规划" % (index + 1, height)

    def set_waypoint(self, index, kind, dwell_s):
        if self.phase in BUSY_PHASES:
            raise ValueError("任务进行中，先停止再改导航点")
        if index < 0 or index >= len(self.waypoints):
            raise ValueError("没有这个导航点")
        if index == len(self.waypoints) - 1 and kind == "pass":
            raise ValueError("路线终点是任务点，请在它后面添加任务点再设为途径点")
        self.waypoints[index] = waypoint(dict(waypoint(self.waypoints[index]), kind=kind, dwell_s=dwell_s))
        self.clear_route()
        self.reason = "第 %d 个导航点已更新，请重新规划" % (index + 1)

    def set_position(self, index, point):
        if self.phase in BUSY_PHASES:
            raise ValueError("任务进行中，先停止再改导航点")
        if index < 0 or index >= len(self.waypoints):
            raise ValueError("没有这个导航点")
        x, y, z = _xyz(point)
        self.waypoints[index] = waypoint(dict(self.waypoints[index], x=x, y=y, z=z))
        self.clear_route()
        self.reason = "第 %d 个导航点位置已更新，请重新规划" % (index + 1)

    def reverse(self):
        if self.phase in BUSY_PHASES:
            raise ValueError("任务进行中，先停止再改导航点")
        self.waypoints.reverse()
        self.terminal_stop()
        self.clear_route()
        self.reason = "已反转导航点顺序，请重新规划"

    def begin_plan(self, direction):
        if self.phase in BUSY_PHASES:
            raise ValueError("任务进行中")
        if direction not in ("forward", "return"):
            raise ValueError("未知的规划方向")
        if direction == "return":
            if self.phase != "finished" or self.direction != "forward":
                raise ValueError("先走完去程，到最后一个点后再原路返回")
            return_legs(self.waypoints)
            self.terminal_stop(0)
        elif not self.waypoints:
            raise ValueError("先添加导航点")
        self.direction = direction
        self.phase = "planning"
        self.segments = []
        self.index = 0
        self.reason = "正在规划"

    def store_plan(self, segments):
        self.segments = [list(segment) for segment in segments]
        self.index = 0
        self.phase = "ready"
        count = len(self.segments)
        if self.direction == "return":
            self.reason = "返回路径已就绪，共 %d 段" % count
        else:
            self.reason = "全局路径已就绪，共 %d 段。橙色局部轨迹要点开始导航后才生成" % count

    def fail_plan(self, leg_number, reason):
        returning = self.direction == "return"
        self.segments = []
        self.index = 0
        if returning:
            self.direction = "forward"
            self.phase = "finished"
        else:
            self.phase = "edit"
        text = REASONS.get(reason, reason or "没有路径")
        self.reason = "第 %d 段没有路径：%s" % (leg_number, text)

    def start(self):
        if self.phase != "ready" or not self.segments:
            raise ValueError("先规划成功，再开始导航")
        self.phase = "running"
        self.index = 0
        self.reason = self.running_reason()
        points = self.waypoints if self.direction == "forward" else self.waypoints[-2::-1]
        route = [waypoint(point) for point in points]
        self.terminal_stop(-1 if self.direction == "forward" else 0)
        route[-1] = waypoint(self.waypoints[-1 if self.direction == "forward" else 0])
        return route

    def view(self):
        return {
            "phase": self.phase,
            "direction": self.direction,
            "waypoints": [waypoint(point) for point in self.waypoints],
            "index": self.index,
            "segments": len(self.segments),
            "target": self.target_number(),
            "current": self.current_badge(),
            "reason": self.reason,
            "dwell_remaining": self.dwell_remaining,
            "can_start": self.phase == "ready" and bool(self.segments),
            "can_return": (self.phase == "finished" and self.direction == "forward" and len(self.waypoints) >= 2),
            "busy": self.phase in BUSY_PHASES,
        }


class PatrolSession(object):
    """The web console edits routes. Fast3D owns execution and progress."""

    def __init__(self, app):
        self.app = app
        self.patrol = Patrol()
        self.lock = threading.RLock()
        self.token = 0
        self.execution_id = None
        self.execution_at = 0.0
        self.block = 0
        self._attached = False
        self.route_document = None
        self.route_dirty = False
        self.pending_alignment = False

    def attach(self):
        if self._attached:
            return
        import rospy
        from fast3d_msgs.msg import PatrolStatus
        self._attached = True
        rospy.Subscriber("/fast3d/patrol_status", PatrolStatus, self._on_status, queue_size=5)
        rospy.Timer(rospy.Duration(0.2), self._tick)

    def view(self):
        with self.lock:
            document = self.route_document or {}
            route = {"id": document.get("id"), "name": document.get("name", ""),
                     "map_id": document.get("map_id"), "map_revision": document.get("map_revision"),
                     "dirty": self.route_dirty, "pending_alignment": self.pending_alignment,
                     "point_count": len(document.get("waypoints", [])) if self.pending_alignment else len(self.patrol.waypoints)}
            return dict(self.patrol.view(), execution_id=self.execution_id, block=self.block, route=route)

    def blocks_single_goal(self):
        with self.lock:
            return self.patrol.blocks_single_goal()

    def has_current_route(self, now):
        with self.lock:
            return bool(self.execution_id and self.block > 0 and self.execution_at and
                        0.0 <= now - self.execution_at < 2.0 and self.patrol.phase in ("running", "dwell"))

    def command(self, body):
        action = body.get("action") if isinstance(body, dict) else None
        try:
            if action in ("route_list", "route_save", "route_load", "route_rename", "route_delete", "route_new"):
                return self._route_command(action, body)
            if action == "add":
                return self._add(body)
            if action == "remove":
                return self._remove(body)
            if action == "move":
                return self._move(body)
            if action == "height":
                return self._height(body)
            if action == "waypoint":
                return self._set_waypoint(body)
            if action == "position":
                return self._position(body)
            if action == "reverse":
                return self._reverse()
            if action == "plan":
                return self._begin("forward")
            if action == "return":
                return self._begin("return")
            if action == "start":
                return self._start()
            if action == "stop":
                self.halt(stop_robot=True, speak=True)
                return {"ok": True}
        except (ValueError, OSError) as exc:
            return {"ok": False, "error": str(exc)}
        return {"ok": False, "error": "未知的多点导航操作"}

    def _manager(self):
        return self.app.stack.saved_maps.open()

    def _routes(self, manager):
        from route_store import RouteStore
        return RouteStore(manager.store)

    def route_list(self, map_id=None):
        manager = self._manager()
        with manager.lock:
            map_id = map_id or (manager.active or {}).get("id")
        if not map_id:
            return {"ok": True, "map_id": None, "map_revision": None, "routes": []}
        meta = manager.store.metadata(map_id)
        return {"ok": True, "map_id": map_id, "map_revision": meta["revision"],
                "routes": self._routes(manager).list(map_id)}

    def _route_command(self, action, body):
        if action == "route_list":
            return self.route_list(body.get("map_id"))
        manager = self._manager()
        with manager.lock:
            active = dict(manager.active or {})
        map_id = body.get("map_id") or active.get("id")
        if action == "route_new":
            with self.lock:
                if self.patrol.phase in BUSY_PHASES:
                    raise ValueError("任务进行中，先停止再新建路线")
                self.token += 1
                self.patrol.reset_for_generation()
                self.route_document = None
                self.route_dirty = False
                self.pending_alignment = False
            self._clear_display_route()
            self._say("已新建路线，请添加导航点")
            return {"ok": True}
        if not map_id:
            raise ValueError("请先加载地图")
        routes = self._routes(manager)
        if action == "route_save":
            from route_store import transform_points
            generation = self._require_generation()
            with manager.lock:
                if not manager.active or manager.active["id"] != map_id or manager.global_lock is None:
                    raise ValueError("请在当前已重定位的地图保存路线")
                if manager.global_lock_generation != generation:
                    raise ValueError("重定位已更新，请重新加载路线")
                active = dict(manager.active)
                with self.lock:
                    if self.patrol.phase in BUSY_PHASES:
                        raise ValueError("任务进行中，先停止再保存路线")
                    points = transform_points([waypoint(point) for point in self.patrol.waypoints], manager.global_lock)
                    document = routes.save(map_id, active["revision"], body.get("name"), points, body.get("route_id"))
                    self.route_document = document
                    self.route_dirty = False
                    self.pending_alignment = False
            self._say("路线「%s」已与当前地图配对保存" % document["name"])
        elif action == "route_load":
            if active.get("id") != map_id:
                raise ValueError("请先加载这条路线对应的地图")
            document = routes.load(map_id, body.get("route_id"))
            self._select_route(document)
            self._say("已加载路线「%s」%s" % (document["name"], "，等待重定位后显示导航点" if self.pending_alignment else "，请重新规划"))
        elif action == "route_rename":
            document = routes.rename(map_id, body.get("route_id"), body.get("name"))
            with self.lock:
                if self.route_document and self.route_document.get("id") == document["id"]:
                    self.route_document["name"] = document["name"]
            self._say("路线已改名为「%s」" % document["name"])
        elif action == "route_delete":
            route_id = body.get("route_id")
            routes.delete(map_id, route_id)
            with self.lock:
                if self.route_document and self.route_document.get("id") == route_id:
                    self.route_document["id"] = None
                    self.route_dirty = True
            self._say("已删除保存的路线")
        result = self.route_list(map_id)
        result["route"] = self.view()["route"]
        return result

    def _select_route(self, document):
        with self.lock:
            if self.patrol.phase in BUSY_PHASES:
                raise ValueError("任务进行中，先停止再加载路线")
            self.token += 1
            self.patrol.reset_for_generation()
            self.route_document = document
            self.route_dirty = False
            self.pending_alignment = True
        self._clear_display_route()
        self._align_saved_route()

    def map_loaded(self, meta):
        """Map selection loads a paired definition; alignment may arrive later."""
        self.halt(stop_robot=True, speak=False)
        with self.lock:
            self.execution_id = None
            self.execution_at = 0.0
            self.block = 0
            self.patrol.reset_for_generation()
            self.route_document = None
            self.route_dirty = False
            self.pending_alignment = False
        listed = self.route_list(meta["id"])
        matches = [route for route in listed["routes"] if route["revision_match"]]
        if len(matches) == 1:
            self._select_route(self._routes(self._manager()).load(meta["id"], matches[0]["id"]))
        return listed["routes"]

    def map_deleted(self, map_id):
        with self.lock:
            if not self.route_document or self.route_document.get("map_id") != map_id:
                return
        self.halt(stop_robot=True, speak=False)
        with self.lock:
            self.execution_id = None
            self.execution_at = 0.0
            self.block = 0
            self.patrol.reset_for_generation()
            self.route_document = None
            self.route_dirty = False
            self.pending_alignment = False

    def _align_saved_route(self):
        from route_store import transform_points
        manager = getattr(getattr(self.app.stack, "saved_maps", None), "manager", None)
        if manager is None:
            return
        with manager.lock:
            active = getattr(manager, "active", None) or {}
            matrix = manager.global_lock
            if matrix is None:
                return
            with self.lock:
                document = self.route_document
                if not self.pending_alignment or not document:
                    return
                if active.get("id") != document["map_id"] or active.get("revision") != document["map_revision"]:
                    return
                self.patrol.waypoints = [waypoint(point) for point in transform_points(document["waypoints"], matrix, inverse=True)]
                self.patrol.terminal_stop()
                self.patrol.bound_generation = int(manager.global_lock_generation)
                self.pending_alignment = False
                self.patrol.reason = "路线已按当前重定位恢复，请规划后开始导航"
        self._push()

    def _edited(self):
        from route_store import transform_points
        manager = getattr(getattr(self.app.stack, "saved_maps", None), "manager", None)
        if manager is not None:
            with manager.lock:
                active = getattr(manager, "active", None)
                if active and manager.global_lock is not None:
                    with self.lock:
                        points = transform_points([waypoint(point) for point in self.patrol.waypoints], manager.global_lock)
                        self.route_document = dict(self.route_document or {}, map_id=active["id"],
                                                   map_revision=active["revision"], frame="map", waypoints=points)
        with self.lock:
            self.route_dirty = True
            self.pending_alignment = False

    def _position(self, body):
        self._require_generation()
        with self.lock:
            self.patrol.set_position(int(body.get("index")), body)
            reason = self.patrol.reason
        self._edited()
        self._clear_display_route()
        self._say(reason)
        return {"ok": True}

    def _reverse(self):
        self._require_generation()
        with self.lock:
            self.patrol.reverse()
            reason = self.patrol.reason
        self._edited()
        self._clear_display_route()
        self._say(reason)
        return {"ok": True}

    def _generation(self):
        stack = getattr(self.app, "stack", None)
        bridge = getattr(stack, "saved_maps", None) if stack is not None else None
        manager = getattr(bridge, "manager", None) if bridge is not None else None
        if manager is None:
            return None
        with manager.lock:
            if getattr(manager, "global_lock", None) is None:
                return None
            return int(manager.global_lock_generation)

    def _require_generation(self):
        generation = self._generation()
        if generation is None:
            raise ValueError("先完成重定位，再添加导航点")
        with self.lock:
            bound = self.patrol.bound_generation
        if bound is not None and bound != generation:
            self._invalidate_generation()
            raise ValueError("重定位已更新，请重新添加导航点")
        return generation

    def _add(self, body):
        generation = self._require_generation()
        with self.lock:
            self.patrol.bound_generation = generation
            self.patrol.add(body)
            reason = self.patrol.reason
        self._edited()
        self._clear_display_route()
        self._say(reason)
        return {"ok": True}

    def _remove(self, body):
        self._require_generation()
        with self.lock:
            self.patrol.remove(int(body.get("index")))
            reason = self.patrol.reason
        self._edited()
        self._clear_display_route()
        self._say(reason)
        return {"ok": True}

    def _move(self, body):
        self._require_generation()
        with self.lock:
            self.patrol.move(int(body.get("index")), int(body.get("delta")))
            reason = self.patrol.reason
        self._edited()
        self._clear_display_route()
        self._say(reason)
        return {"ok": True}

    def _height(self, body):
        self._require_generation()
        with self.lock:
            self.patrol.set_height(int(body.get("index")), body.get("z"))
            reason = self.patrol.reason
        self._edited()
        self._clear_display_route()
        self._say(reason)
        return {"ok": True}

    def _set_waypoint(self, body):
        self._require_generation()
        with self.lock:
            self.patrol.set_waypoint(int(body.get("index")), body.get("kind"), body.get("dwell_s"))
            reason = self.patrol.reason
        self._edited()
        self._clear_display_route()
        self._say(reason)
        return {"ok": True}

    def _begin(self, direction):
        self._require_generation()
        with self.lock:
            self.patrol.begin_plan(direction)
            self.token += 1
            token = self.token
            generation = self.patrol.bound_generation
        if direction == "return":
            self._edited()
        self._clear_display_route()
        self._say("正在规划全局路径")
        threading.Thread(target=self._plan_job, args=(direction, token, generation),
                         name="patrol-plan", daemon=True).start()
        return {"ok": True}

    def _ensure_mission_nav(self):
        ensure = getattr(getattr(self.app, "stack", None), "ensure_nav_for_mission", None)
        if ensure is None:
            return True
        ok, error = ensure()
        if ok:
            return True
        with self.lock:
            self.token += 1
            if self.patrol.phase == "planning":
                self.patrol.phase = "edit"
            self.patrol.reason = error
        self._say(error, "error")
        return False

    def _plan_job(self, direction, token, generation):
        with self.lock:
            if token != self.token:
                return
        if not self._ensure_mission_nav():
            return
        try:
            with self.lock:
                waypoints = list(self.patrol.waypoints)
            if direction == "return":
                legs = return_legs(waypoints)
            else:
                pose = self._pose()
                if pose is None:
                    raise ValueError("还没有当前位置")
                legs = forward_legs(pose, waypoints)
            segments = []
            for number, (start, goal) in enumerate(legs, start=1):
                with self.lock:
                    if token != self.token:
                        return
                    self.patrol.reason = "正在规划第 %d/%d 段" % (number, len(legs))
                self._push()
                ok, reason, points = self._call_planner(start, goal)
                with self.lock:
                    if token != self.token:
                        return
                if self._generation() != generation:
                    self._invalidate_generation()
                    return
                if not ok or len(points) < 1:
                    with self.lock:
                        if token != self.token:
                            return
                        self.patrol.fail_plan(number, reason)
                        text = self.patrol.reason
                    self._clear_display_route()
                    self._say(text, "error")
                    return
                if len(points) == 1:
                    points = [points[0], points[0]]
                segments.append(points)
            route = concatenate(segments)
            with self.lock:
                if token != self.token or self._generation() != generation:
                    return
                self.patrol.store_plan(segments)
                text = self.patrol.reason
            self._show_route(route)
            self._say(text)
        except ValueError as exc:
            with self.lock:
                if token != self.token:
                    return
                self.patrol.phase = "edit"
                self.patrol.reason = str(exc)
            self._say(str(exc), "error")

    def _start(self):
        self._require_generation()
        stack = getattr(self.app, "stack", None)
        control = getattr(self.app, "control", None)
        if getattr(stack, "estop", False) or (control is not None and
                (control.owner is not None or control._mode(time.monotonic()) != "IDLE")):
            return {"ok": False, "error": "请先结束遥控或当前导航，再开始多点任务"}
        ensure = getattr(getattr(self.app, "stack", None), "ensure_nav_for_mission", None)
        if ensure is not None:
            ok, error = ensure()
            if not ok:
                return {"ok": False, "error": error}
        self._require_generation()
        with self.lock:
            route = self.patrol.start()
            self.execution_id = uuid.uuid4().hex
            self.execution_at = time.monotonic()
            self.block = 0
            self.app.bridge.begin_patrol_stream()
            ok, reason = self._call_start(self.execution_id, route)
            if not ok:
                self.execution_id = None
                self.execution_at = 0.0
                self.patrol.phase = "ready"
                self.patrol.reason = REASONS.get(reason, reason)
            elif control is not None:
                control._request("nav_on")
            message = self.patrol.reason
            execution_id = self.execution_id
        self._say(message, "info" if ok else "error")
        return {"ok": True, "execution_id": execution_id} if ok else {"ok": False, "error": message}

    def _call_start(self, execution_id, route):
        import rospy
        from fast3d_msgs.srv import StartPatrol
        from geometry_msgs.msg import Point
        try:
            rospy.wait_for_service(START_SERVICE, timeout=2.0)
            start = rospy.ServiceProxy(START_SERVICE, StartPatrol)
            response = start(execution_id, [Point(*_xyz(point)) for point in route],
                             [point["kind"] == "pass" for point in route],
                             [point["dwell_s"] for point in route], True)
        except (rospy.ROSException, rospy.ServiceException):
            return False, "service_unavailable"
        return response.success, response.reason

    def halt(self, stop_robot=True, speak=True):
        with self.lock:
            moving = bool(self.execution_at)
            self.token += 1
            if stop_robot and moving:
                self.patrol.phase = "stopping"
                self.patrol.reason = "正在停止，等待机体和运控回执"
            else:
                self.execution_id = None
                self.execution_at = 0.0
                self.block = 0
                self.patrol.clear_route()
                self.patrol.reason = "已停止"
                self.patrol.phase = "edit"
        self._clear_display_route()
        if stop_robot and moving:
            self._stop_robot()
        if speak:
            self._say("正在停止多点导航" if moving and stop_robot else "已停止多点导航")
        else:
            self._push()

    def _invalidate_generation(self):
        with self.lock:
            if self.patrol.bound_generation is None and not self.patrol.waypoints:
                return
            moving = bool(self.execution_at)
            self.token += 1
            self.execution_id = None
            self.execution_at = 0.0
            self.block = 0
            self.patrol.reset_for_generation()
            self.pending_alignment = bool(self.route_document and self.route_document.get("waypoints"))
        self._clear_display_route()
        if moving:
            self._stop_robot()
        self._say("重定位已更新，旧路径已清除，路线等待重新对齐" if self.pending_alignment else "重定位已更新，导航点已清空", "warn")

    def _tick(self, _event):
        if self.pending_alignment:
            self._align_saved_route()
        current = self._generation()
        with self.lock:
            bound = self.patrol.bound_generation
        if bound is not None and current != bound:
            self._invalidate_generation()
            return
        with self.lock:
            if not self.execution_at or time.monotonic() - self.execution_at < 5.0:
                return
            self.execution_at = 0.0
            self.patrol.phase = "failed"
            self.patrol.reason = "全局规划服务失去响应，任务已停止"
        self._stop_robot()
        self._clear_display_route()
        self._say(self.patrol.reason, "error")

    def _on_status(self, msg):
        terminal = msg.phase in ("finished", "failed", "cancelled")
        with self.lock:
            if not self.execution_at or msg.execution_id != self.execution_id:
                return
            self.execution_at = 0.0 if terminal else time.monotonic()
            previous = (self.patrol.phase, self.patrol.index, self.patrol.reason, self.block)
            self.patrol.phase = msg.phase
            self.patrol.index = msg.index
            self.block = msg.block
            self.patrol.dwell_remaining = max(0.0, float(msg.dwell_remaining)) if msg.phase == "dwell" else 0.0
            if msg.phase == "running":
                self.patrol.reason = "%s · %s" % (self.patrol.running_reason(), self._drive_feedback())
            elif msg.phase == "planning":
                self.patrol.reason = "正在从实时位姿规划第 %d 组导航点" % msg.block
            elif msg.phase == "dwell":
                remaining = max(0, int(math.ceil(msg.dwell_remaining)))
                self.patrol.reason = "已停稳，停留 %d 秒" % remaining if remaining else "已停稳，确认到达"
            elif msg.phase == "stopping":
                self.patrol.reason = "路径已清除，等待机体和运控停稳回执"
            elif msg.phase == "finished":
                self.patrol.reason = "已到达终点并停稳"
            elif msg.phase == "failed":
                self.patrol.reason = "任务执行失败：%s" % REASONS.get(msg.reason, msg.reason)
            else:
                self.patrol.reason = "已停止多点导航"
            reason = self.patrol.reason
            changed = previous != (self.patrol.phase, self.patrol.index, reason, self.block)
        if terminal:
            control = getattr(self.app, "control", None)
            if control is not None:
                control._request("nav_off")
            self._clear_display_route()
            self._say(reason, "error" if msg.phase == "failed" else "info")
        elif changed:
            self._push()

    def _drive_feedback(self):
        bridge = self.app.bridge
        status = getattr(bridge, "robot_status", {})
        seen = getattr(bridge, "robot_status_at", 0.0)
        if (not seen or time.monotonic() - seen > 0.8 or not status.get("ok") or
                status.get("control_source") != "navigation" or status.get("state") != "RL" or
                status.get("rc_fresh") is not True or status.get("controller_fresh") is not True):
            return "路径已发布，等待运控连接"
        age = status.get("velocity_age_s")
        velocity = status.get("applied_velocity")
        if (type(age) in (int, float) and 0.0 <= age < 1.0 and not status.get("velocity_reason") and
                isinstance(velocity, list) and len(velocity) == 3 and
                all(type(value) in (int, float) and math.isfinite(value) for value in velocity)):
            return "路径已发布，运控在线并已反馈速度"
        return "路径已发布，运控在线，等待速度反馈"

    def _pose(self):
        bridge = getattr(self.app, "bridge", None)
        pose = getattr(bridge, "pose_xyz", None) if bridge is not None else None
        if pose is None or len(pose) < 3:
            return None
        return _xyz(pose)

    def _call_planner(self, start, goal):
        import rospy
        from fast3d_msgs.srv import PlanSegment
        try:
            rospy.wait_for_service(PLAN_SERVICE, timeout=2.0)
            proxy = rospy.ServiceProxy(PLAN_SERVICE, PlanSegment)
            response = proxy(start[0], start[1], start[2], goal[0], goal[1], goal[2])
        except Exception:
            return False, "service_unavailable", []
        if not getattr(response, "success", False):
            return False, getattr(response, "reason", "") or "no_connected_path", []
        xs, ys, zs = list(response.xs), list(response.ys), list(response.zs)
        if not (len(xs) == len(ys) == len(zs)) or not xs:
            return False, "no_connected_path", []
        points = []
        for x, y, z in zip(xs, ys, zs):
            try:
                points.append(_xyz((x, y, z)))
            except ValueError:
                return False, "invalid_point", []
        return True, "", points

    def _show_active(self, points):
        hub = getattr(getattr(self.app, "bridge", None), "hub", None)
        if hub is None or not hasattr(hub, "set_global_path"):
            return
        import numpy as np
        hub.set_global_path(np.asarray(points, dtype=np.float32) if points else None)

    def _show_route(self, points):
        hub = getattr(getattr(self.app, "bridge", None), "hub", None)
        if hub is not None and hasattr(hub, "set_mission_route"):
            import numpy as np
            hub.set_mission_route(np.asarray(points, dtype=np.float32) if points else None)

    def _clear_display_route(self):
        hub = getattr(getattr(self.app, "bridge", None), "hub", None)
        if hub is not None and hasattr(hub, "set_mission_route"):
            hub.set_mission_route(None)
        self._show_active(None)

    def _stop_robot(self):
        bridge = getattr(self.app, "bridge", None)
        if bridge is not None and hasattr(bridge, "cancel_nav"):
            bridge.cancel_nav()

    def _say(self, text, level="info"):
        stack = getattr(self.app, "stack", None)
        if stack is not None and hasattr(stack, "say"):
            stack.say(text, level)
        else:
            self._push()

    def _push(self):
        stack = getattr(self.app, "stack", None)
        if stack is not None and hasattr(stack, "push"):
            stack.push()
