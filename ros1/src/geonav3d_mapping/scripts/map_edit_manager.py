#!/usr/bin/env python3
"""
GeoNav3D Map Edit Manager
=========================

Maintains a non-destructive overlay of human edits on top of the original
PCD-derived OctoMap. Edits are recorded as an ordered operation log, persisted
as ``edits.yaml`` and replayed on load. The manager produces:

* ``/edited_occupied_markers`` (``visualization_msgs/Marker`` CUBE_LIST) - the
  merged occupied set (``original ∪ added_occupied − removed_occupied``). The
  3D path planner already consumes this topic and rebuilds its OcTree from it.
* ``/edited_preblocked_cells_markers`` (CUBE_LIST) - user-added preblocked
  cells. The planner adds these on top of its auto-derived preblocked set.
* ``/map_edit/overlay_markers`` (``visualization_msgs/MarkerArray``) - three
  colour-coded namespaces showing the edit delta to Web/RViz clients.

The manager exposes ROS services for ``apply_op``, ``undo``, ``redo``,
``clear``, ``save_edits`` and ``load_edits``.
"""

from __future__ import annotations

import os
import threading
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Set, Tuple

import rospy
import yaml
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

from geonav3d_msgs.srv import (
    ApplyMapEdit,
    ApplyMapEditRequest,
    ApplyMapEditResponse,
    ClearMapEdits,
    ClearMapEditsResponse,
    LoadMapEdits,
    LoadMapEditsResponse,
    RedoMapEdit,
    RedoMapEditResponse,
    SaveMapEdits,
    SaveMapEditsResponse,
    UndoMapEdit,
    UndoMapEditResponse,
)


VoxelKey = Tuple[int, int, int]
OP_TYPES = (
    "add_occupied",
    "remove_occupied",
    "add_preblocked",
    "remove_preblocked",
)


class EditOp:
    """One human edit step. ``cells`` is stored as voxel keys for exactness."""

    __slots__ = ("op_id", "op_type", "cells", "ts", "source")

    def __init__(
        self,
        op_id: int,
        op_type: str,
        cells: Set[VoxelKey],
        ts: str,
        source: str,
    ):
        self.op_id = op_id
        self.op_type = op_type
        self.cells = set(cells)
        self.ts = ts
        self.source = source


class MapEditManager:
    def __init__(self):
        self._lock = threading.RLock()

        self.frame_id = rospy.get_param("~frame_id", "map")
        self.default_resolution = float(rospy.get_param("~resolution", 0.2))
        self.resolution = self.default_resolution

        self.raw_marker_topic = rospy.get_param(
            "~raw_occupied_marker_topic", "/octomap_raw_occupied_markers"
        )
        self.edited_occ_topic = rospy.get_param(
            "~edited_occupied_marker_topic", "/edited_occupied_markers"
        )
        self.edited_pre_topic = rospy.get_param(
            "~edited_preblocked_marker_topic", "/edited_preblocked_cells_markers"
        )
        self.overlay_topic = rospy.get_param(
            "~overlay_marker_topic", "/map_edit/overlay_markers"
        )
        self.pcd_source = rospy.get_param("~pcd_source", "")
        self.autoload_edits = rospy.get_param("~autoload_edits", "")

        self.original_voxels: Set[VoxelKey] = set()
        self.original_voxels_hash: int = 0
        self.has_raw_map = False
        self.op_log: List[EditOp] = []
        self.redo_stack: List[EditOp] = []
        self._next_op_id = 1

        self.added_occupied: Set[VoxelKey] = set()
        self.removed_occupied: Set[VoxelKey] = set()
        self.added_preblocked: Set[VoxelKey] = set()
        self.removed_preblocked: Set[VoxelKey] = set()

        self.edited_occ_pub = rospy.Publisher(
            self.edited_occ_topic, Marker, queue_size=1, latch=True
        )
        self.edited_pre_pub = rospy.Publisher(
            self.edited_pre_topic, Marker, queue_size=1, latch=True
        )
        self.overlay_pub = rospy.Publisher(
            self.overlay_topic, MarkerArray, queue_size=1, latch=True
        )

        rospy.Subscriber(
            self.raw_marker_topic, Marker, self._on_raw_marker, queue_size=1
        )

        rospy.Service("~apply_op", ApplyMapEdit, self._handle_apply_op)
        rospy.Service("~undo", UndoMapEdit, self._handle_undo)
        rospy.Service("~redo", RedoMapEdit, self._handle_redo)
        rospy.Service("~clear", ClearMapEdits, self._handle_clear)
        rospy.Service("~save_edits", SaveMapEdits, self._handle_save_edits)
        rospy.Service("~load_edits", LoadMapEdits, self._handle_load_edits)

        if self.autoload_edits:
            rospy.Timer(
                rospy.Duration(1.0), self._autoload_once, oneshot=True
            )

        rospy.loginfo(
            "map_edit_manager started. raw=%s edited_occ=%s edited_pre=%s overlay=%s",
            self.raw_marker_topic,
            self.edited_occ_topic,
            self.edited_pre_topic,
            self.overlay_topic,
        )

    # ------------------------------------------------------------------
    # Grid utilities
    # ------------------------------------------------------------------

    def _world_to_key(self, x: float, y: float, z: float) -> VoxelKey:
        r = self.resolution
        return (
            int(round((x - 0.5 * r) / r)),
            int(round((y - 0.5 * r) / r)),
            int(round((z - 0.5 * r) / r)),
        )

    def _key_to_world(self, key: VoxelKey) -> Tuple[float, float, float]:
        r = self.resolution
        half = 0.5 * r
        return (key[0] * r + half, key[1] * r + half, key[2] * r + half)

    def _expand_brush(
        self, world_points: List[Tuple[float, float, float]], radius: float
    ) -> Set[VoxelKey]:
        r = self.resolution
        if r <= 0.0:
            return set()
        out: Set[VoxelKey] = set()
        eff_radius = max(0.0, float(radius))
        for wx, wy, wz in world_points:
            if eff_radius <= 0.5 * r:
                out.add(self._world_to_key(wx, wy, wz))
                continue
            n = int(eff_radius / r) + 1
            r_sq = eff_radius * eff_radius
            cx, cy, cz = self._world_to_key(wx, wy, wz)
            for dx in range(-n, n + 1):
                for dy in range(-n, n + 1):
                    for dz in range(-n, n + 1):
                        cand = (cx + dx, cy + dy, cz + dz)
                        center = self._key_to_world(cand)
                        ddx = center[0] - wx
                        ddy = center[1] - wy
                        ddz = center[2] - wz
                        if ddx * ddx + ddy * ddy + ddz * ddz <= r_sq:
                            out.add(cand)
        return out

    def _snap_remove_targets(
        self,
        world_points: List[Tuple[float, float, float]],
        target_set: Set[VoxelKey],
    ) -> Set[VoxelKey]:
        """
        把 remove_* 单点（半径 0）操作吸附到 ``target_set`` 中最近的体素中心。

        外部（Web 端 raycast、RViz 的 ``/clicked_point`` 等）传来的世界坐标
        通常正好落在体素表面，``_world_to_key`` 在边界处会 banker 舍入到错误
        的相邻 voxel，导致"点了原始格子但没生效"。这里在 27 邻域里搜索一次：
        若候选格子不在目标集合中，但其 3x3x3 邻域内存在目标集合中的格子，
        则改用最近的那个；这样 Web 与 RViz 路径都能稳定命中。
        """
        if not target_set:
            return set()
        r = self.resolution
        out: Set[VoxelKey] = set()
        for wx, wy, wz in world_points:
            candidate = self._world_to_key(wx, wy, wz)
            if candidate in target_set:
                out.add(candidate)
                continue
            best_key = None
            best_dist_sq = float("inf")
            cx, cy, cz = candidate
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for dz in (-1, 0, 1):
                        cand = (cx + dx, cy + dy, cz + dz)
                        if cand not in target_set:
                            continue
                        center = self._key_to_world(cand)
                        ddx = center[0] - wx
                        ddy = center[1] - wy
                        ddz = center[2] - wz
                        d_sq = ddx * ddx + ddy * ddy + ddz * ddz
                        if d_sq < best_dist_sq:
                            best_dist_sq = d_sq
                            best_key = cand
            # Only accept snap if within one voxel radius (= sqrt(3) * r / 2
            # gives the longest possible distance from a face-hit to a
            # neighbour center). Use r^2 as a generous bound.
            if best_key is not None and best_dist_sq <= (r * r):
                out.add(best_key)
            else:
                # No nearby target — keep the raw candidate so the user sees
                # affected_cells=1 followed by a no-op rather than silently
                # eating the click.
                out.add(candidate)
        return out

    # ------------------------------------------------------------------
    # Raw map intake
    # ------------------------------------------------------------------

    def _on_raw_marker(self, msg: Marker):
        if msg.type != Marker.CUBE_LIST:
            rospy.logwarn_throttle(5.0, "Raw occupied marker is not CUBE_LIST; ignored.")
            return
        scale = max(msg.scale.x, msg.scale.y, msg.scale.z)
        if scale <= 0.0:
            rospy.logwarn_throttle(5.0, "Raw occupied marker scale is invalid; ignored.")
            return
        new_resolution = float(scale)
        voxels: Set[VoxelKey] = set()
        for p in msg.points:
            r = new_resolution
            voxels.add((
                int(round((p.x - 0.5 * r) / r)),
                int(round((p.y - 0.5 * r) / r)),
                int(round((p.z - 0.5 * r) / r)),
            ))
        new_hash = hash(frozenset(voxels))
        with self._lock:
            resolution_changed = (
                self.has_raw_map and abs(new_resolution - self.resolution) > 1e-6
            )
            if (
                self.has_raw_map
                and not resolution_changed
                and new_hash == self.original_voxels_hash
            ):
                return
            if resolution_changed and self.op_log:
                rospy.logwarn(
                    "Resolution changed (%.4f -> %.4f); clearing existing edits.",
                    self.resolution,
                    new_resolution,
                )
                self.op_log.clear()
                self.redo_stack.clear()
                self._reset_derived_sets()
            self.resolution = new_resolution
            if msg.header.frame_id:
                self.frame_id = msg.header.frame_id
            self.original_voxels = voxels
            self.original_voxels_hash = new_hash
            self.has_raw_map = True
            self._republish_all()
        rospy.loginfo(
            "Raw occupied map updated: %d voxels (resolution=%.3f)",
            len(self.original_voxels),
            self.resolution,
        )

    # ------------------------------------------------------------------
    # Op log application
    # ------------------------------------------------------------------

    def _reset_derived_sets(self):
        self.added_occupied.clear()
        self.removed_occupied.clear()
        self.added_preblocked.clear()
        self.removed_preblocked.clear()

    def _apply_op_to_state(self, op: EditOp):
        cells = op.cells
        if op.op_type == "add_occupied":
            self.added_occupied |= cells
            self.removed_occupied -= cells
        elif op.op_type == "remove_occupied":
            self.removed_occupied |= cells
            self.added_occupied -= cells
        elif op.op_type == "add_preblocked":
            self.added_preblocked |= cells
            self.removed_preblocked -= cells
        elif op.op_type == "remove_preblocked":
            self.removed_preblocked |= cells
            self.added_preblocked -= cells

    def _rebuild_derived_sets(self):
        self._reset_derived_sets()
        for op in self.op_log:
            self._apply_op_to_state(op)

    # ------------------------------------------------------------------
    # Service handlers
    # ------------------------------------------------------------------

    def _handle_apply_op(self, req: ApplyMapEditRequest) -> ApplyMapEditResponse:
        res = ApplyMapEditResponse()
        if not self.has_raw_map:
            res.success = False
            res.message = "raw occupied map not yet received"
            return res
        if req.op_type not in OP_TYPES:
            res.success = False
            res.message = "unsupported op_type: {}".format(req.op_type)
            return res
        if not req.points:
            res.success = False
            res.message = "points list is empty"
            return res

        world_points = [(float(p.x), float(p.y), float(p.z)) for p in req.points]
        eff_radius = max(0.0, float(req.radius))
        snap_to_remove = req.op_type in ("remove_occupied", "remove_preblocked")
        if snap_to_remove and eff_radius <= 0.5 * self.resolution:
            with self._lock:
                if req.op_type == "remove_occupied":
                    target_set = (self.original_voxels | self.added_occupied) - self.removed_occupied
                else:
                    target_set = self.added_preblocked - self.removed_preblocked
            cells = self._snap_remove_targets(world_points, target_set)
        else:
            cells = self._expand_brush(world_points, req.radius)
        if not cells:
            res.success = False
            res.message = "brush expanded to zero cells"
            return res

        with self._lock:
            op = EditOp(
                op_id=self._next_op_id,
                op_type=req.op_type,
                cells=cells,
                ts=datetime.utcnow().isoformat(timespec="seconds") + "Z",
                source=req.source or "unknown",
            )
            self._next_op_id += 1
            self.op_log.append(op)
            self.redo_stack.clear()
            self._apply_op_to_state(op)
            self._republish_all()

        res.success = True
        res.message = "applied {} on {} cells".format(req.op_type, len(cells))
        res.affected_cells = len(cells)
        res.op_id = op.op_id
        rospy.loginfo(
            "apply_op id=%d type=%s cells=%d source=%s",
            op.op_id,
            op.op_type,
            len(cells),
            op.source,
        )
        return res

    def _handle_undo(self, _req) -> UndoMapEditResponse:
        res = UndoMapEditResponse()
        with self._lock:
            if not self.op_log:
                res.success = False
                res.message = "nothing to undo"
                res.remaining_ops = 0
                return res
            op = self.op_log.pop()
            self.redo_stack.append(op)
            self._rebuild_derived_sets()
            self._republish_all()
            res.success = True
            res.message = "undone op_id={}".format(op.op_id)
            res.op_id = op.op_id
            res.remaining_ops = len(self.op_log)
        rospy.loginfo("undo op_id=%d remaining=%d", res.op_id, res.remaining_ops)
        return res

    def _handle_redo(self, _req) -> RedoMapEditResponse:
        res = RedoMapEditResponse()
        with self._lock:
            if not self.redo_stack:
                res.success = False
                res.message = "nothing to redo"
                res.remaining_ops = len(self.op_log)
                return res
            op = self.redo_stack.pop()
            self.op_log.append(op)
            self._apply_op_to_state(op)
            self._republish_all()
            res.success = True
            res.message = "redone op_id={}".format(op.op_id)
            res.op_id = op.op_id
            res.remaining_ops = len(self.op_log)
        rospy.loginfo("redo op_id=%d remaining=%d", res.op_id, res.remaining_ops)
        return res

    def _handle_clear(self, _req) -> ClearMapEditsResponse:
        res = ClearMapEditsResponse()
        with self._lock:
            cleared = len(self.op_log)
            self.op_log.clear()
            self.redo_stack.clear()
            self._reset_derived_sets()
            self._republish_all()
        res.success = True
        res.message = "cleared {} ops".format(cleared)
        res.cleared_ops = cleared
        rospy.loginfo("clear: %d ops removed", cleared)
        return res

    def _handle_save_edits(self, req: SaveMapEdits._request_class) -> SaveMapEditsResponse:
        res = SaveMapEditsResponse()
        if not req.path:
            res.success = False
            res.message = "path is empty"
            return res
        try:
            path = Path(os.path.expanduser(req.path))
            path.parent.mkdir(parents=True, exist_ok=True)
            with self._lock:
                payload = self._serialize_state()
            tmp = path.with_suffix(path.suffix + ".tmp")
            with tmp.open("w", encoding="utf-8") as fh:
                yaml.safe_dump(payload, fh, sort_keys=False, allow_unicode=True)
            os.replace(tmp, path)
            res.success = True
            res.message = "saved to {}".format(path)
            res.op_count = len(payload.get("ops", []))
            rospy.loginfo("save_edits: %d ops -> %s", res.op_count, path)
        except (OSError, yaml.YAMLError) as exc:
            res.success = False
            res.message = "save failed: {}".format(exc)
        return res

    def _handle_load_edits(self, req: LoadMapEdits._request_class) -> LoadMapEditsResponse:
        res = LoadMapEditsResponse()
        if not req.path:
            res.success = False
            res.message = "path is empty"
            return res
        try:
            path = Path(os.path.expanduser(req.path))
            if not path.exists():
                res.success = False
                res.message = "file not found: {}".format(path)
                return res
            with path.open("r", encoding="utf-8") as fh:
                payload = yaml.safe_load(fh) or {}
            self._load_state(payload)
            res.success = True
            res.message = "loaded {} ops from {}".format(len(self.op_log), path)
            res.op_count = len(self.op_log)
            rospy.loginfo("load_edits: %d ops <- %s", res.op_count, path)
        except (OSError, yaml.YAMLError, ValueError) as exc:
            res.success = False
            res.message = "load failed: {}".format(exc)
        return res

    def _autoload_once(self, _event):
        try:
            req = LoadMapEdits._request_class()
            req.path = self.autoload_edits
            self._handle_load_edits(req)
        except Exception as exc:  # pylint: disable=broad-except
            rospy.logerr("autoload edits failed: %s", exc)

    # ------------------------------------------------------------------
    # Serialization
    # ------------------------------------------------------------------

    def _serialize_state(self) -> Dict:
        ops = []
        for op in self.op_log:
            ops.append(
                {
                    "op_id": int(op.op_id),
                    "type": op.op_type,
                    "ts": op.ts,
                    "source": op.source,
                    "cells": [list(map(int, k)) for k in sorted(op.cells)],
                }
            )
        return {
            "version": 1,
            "pcd_source": self.pcd_source,
            "resolution": float(self.resolution),
            "frame_id": self.frame_id,
            "ops": ops,
        }

    def _load_state(self, payload: Dict):
        if not isinstance(payload, dict):
            raise ValueError("payload must be a mapping")
        version = payload.get("version", 1)
        if version != 1:
            raise ValueError("unsupported edits.yaml version: {}".format(version))
        resolution = float(payload.get("resolution", self.resolution))
        frame_id = str(payload.get("frame_id", self.frame_id))
        ops_raw = payload.get("ops") or []
        new_ops: List[EditOp] = []
        max_id = 0
        for entry in ops_raw:
            op_type = str(entry.get("type", ""))
            if op_type not in OP_TYPES:
                raise ValueError("unknown op type: {}".format(op_type))
            cells_raw = entry.get("cells") or []
            cells: Set[VoxelKey] = set()
            for c in cells_raw:
                if len(c) != 3:
                    raise ValueError("cell must have 3 ints: {}".format(c))
                cells.add((int(c[0]), int(c[1]), int(c[2])))
            op_id = int(entry.get("op_id", 0))
            new_ops.append(
                EditOp(
                    op_id=op_id,
                    op_type=op_type,
                    cells=cells,
                    ts=str(entry.get("ts", "")),
                    source=str(entry.get("source", "load")),
                )
            )
            if op_id > max_id:
                max_id = op_id
        with self._lock:
            self.resolution = resolution
            self.frame_id = frame_id
            self.op_log = new_ops
            self.redo_stack = []
            self._next_op_id = max_id + 1
            self._rebuild_derived_sets()
            self._republish_all()

    # ------------------------------------------------------------------
    # Publishing
    # ------------------------------------------------------------------

    def _republish_all(self):
        self._publish_edited_occupied()
        self._publish_edited_preblocked()
        self._publish_overlay_markers()

    def _make_cube_marker(
        self,
        ns: str,
        marker_id: int,
        cells: Set[VoxelKey],
        color: Tuple[float, float, float, float],
        scale_factor: float = 1.0,
    ) -> Marker:
        marker = Marker()
        marker.header.stamp = rospy.Time.now()
        marker.header.frame_id = self.frame_id
        marker.ns = ns
        marker.id = marker_id
        marker.type = Marker.CUBE_LIST
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        size = self.resolution * scale_factor
        marker.scale.x = size
        marker.scale.y = size
        marker.scale.z = size
        marker.color.r = float(color[0])
        marker.color.g = float(color[1])
        marker.color.b = float(color[2])
        marker.color.a = float(color[3])
        for key in cells:
            wx, wy, wz = self._key_to_world(key)
            p = Point()
            p.x = wx
            p.y = wy
            p.z = wz
            marker.points.append(p)
        return marker

    def _publish_edited_occupied(self):
        with self._lock:
            merged = (self.original_voxels | self.added_occupied) - self.removed_occupied
            marker = self._make_cube_marker(
                "edited_occupied",
                0,
                merged,
                (0.96, 0.78, 0.36, 1.0),
            )
        self.edited_occ_pub.publish(marker)

    def _publish_edited_preblocked(self):
        with self._lock:
            preblocked = set(self.added_preblocked) - self.removed_preblocked
            marker = self._make_cube_marker(
                "edited_preblocked",
                0,
                preblocked,
                (0.30, 0.50, 1.0, 0.95),
            )
        self.edited_pre_pub.publish(marker)

    def _publish_overlay_markers(self):
        array = MarkerArray()
        with self._lock:
            add_occ_marker = self._make_cube_marker(
                "edit_add_occupied",
                0,
                self.added_occupied - self.original_voxels,
                (1.0, 0.32, 0.40, 0.95),
                scale_factor=1.04,
            )
            rm_occ_marker = self._make_cube_marker(
                "edit_remove_occupied",
                0,
                self.removed_occupied & self.original_voxels,
                (0.70, 0.70, 0.70, 0.40),
                scale_factor=1.06,
            )
            add_pre_marker = self._make_cube_marker(
                "edit_add_preblocked",
                0,
                self.added_preblocked,
                (0.30, 0.55, 1.0, 0.88),
                scale_factor=1.02,
            )
        array.markers.append(add_occ_marker)
        array.markers.append(rm_occ_marker)
        array.markers.append(add_pre_marker)
        self.overlay_pub.publish(array)


def main():
    rospy.init_node("map_edit_manager")
    MapEditManager()
    rospy.spin()


if __name__ == "__main__":
    main()
