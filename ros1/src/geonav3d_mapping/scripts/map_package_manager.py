#!/usr/bin/env python3
"""
GeoNav3D Map Package Manager
Manages saving and loading of navigation map packages (OctoMap + layers).
Ported from jie_octomap map_package_manager (ROS2) to ROS1.
"""

from __future__ import annotations

import copy
import hashlib
import os
import shutil
import time
import threading
from pathlib import Path
from typing import Optional

import numpy as np
import rospy
import yaml
from geometry_msgs.msg import Point
from octomap_msgs.msg import Octomap
from sensor_msgs.msg import PointCloud2, PointField
from visualization_msgs.msg import Marker
import sensor_msgs.point_cloud2 as pc2

from std_srvs.srv import Empty, EmptyResponse

from geonav3d_msgs.srv import (
    ExportNavigationSnapshot,
    ExportNavigationSnapshotRequest,
    GetNavigationMapMeta,
    GetNavigationMapMetaRequest,
    LoadMapEdits,
    LoadMapEditsRequest,
    LoadNavigationMapPackage,
    LoadNavigationMapPackageResponse,
    SaveMapEdits,
    SaveMapEditsRequest,
    SaveNavigationMapPackage,
    SaveNavigationMapPackageResponse,
)


class MapPackageManager:
    def __init__(self):
        self._lock = threading.Lock()

        octomap_topic = rospy.get_param("~octomap_topic", "/octomap")
        occupied_marker_topic = rospy.get_param("~occupied_marker_topic", "/octomap_occupied_markers")
        preblocked_topic = rospy.get_param("~preblocked_topic", "/preblocked_cells_markers")
        traversable_topic = rospy.get_param("~traversable_topic", "/traversable_cells_markers")
        risk_cost_topic = rospy.get_param("~risk_cost_topic", "/risk_cost_cells")
        planner_meta_service = rospy.get_param("~planner_meta_service", "/geonav3d_path_node/get_meta")
        planner_export_service = rospy.get_param("~planner_export_service", "/geonav3d_path_node/export_snapshot")
        autoload_package_path = rospy.get_param("~autoload_package_path", "")
        self._edit_save_service = rospy.get_param(
            "~edit_save_service", "/map_edit_manager/save_edits"
        )
        self._edit_load_service = rospy.get_param(
            "~edit_load_service", "/map_edit_manager/load_edits"
        )
        self._occupied_republish_service = rospy.get_param(
            "~occupied_republish_service", "/octomap_to_occupied_markers/republish"
        )
        self._edits_filename = rospy.get_param("~edits_filename", "edits.yaml")
        self._pcd_source = rospy.get_param("~pcd_source", "")
        self._max_occupied_voxels = int(rospy.get_param("~max_occupied_voxels", 12000))

        # 统一的目录约定：所有"地图包" shortname 都解析到 packages_dir 下；
        # save_package 成功后自动更新 packages_dir/latest_symlink_name 指向最新包。
        default_packages_dir = os.path.expanduser("~/GeoNav3D/maps/packages")
        self._packages_dir = Path(
            rospy.get_param("~packages_dir", default_packages_dir)
        ).expanduser()
        self._default_package_name = rospy.get_param(
            "~default_package_name", "latest_pkg"
        )
        self._latest_symlink_name = rospy.get_param("~latest_symlink_name", "latest")
        try:
            self._packages_dir.mkdir(parents=True, exist_ok=True)
        except OSError as exc:
            rospy.logwarn("Cannot create packages_dir %s: %s", self._packages_dir, exc)

        # default_package_path 允许显式传入完整路径（优先级最高）；
        # 否则由 packages_dir + default_package_name 拼接。这给 edit_map.sh
        # 在 --out 指向 packages_dir 之外的绝对路径时一个干净的传递通道。
        explicit_default_path = rospy.get_param("~default_package_path", "")
        if explicit_default_path:
            resolved_default_path = os.path.expanduser(
                os.path.expandvars(explicit_default_path)
            )
        else:
            resolved_default_path = str(
                self._packages_dir / self._default_package_name
            )

        # Expose resolved defaults so the rqt panel / Web UI can pre-fill the
        # path input box and so navigation.launch can read the same convention.
        rospy.set_param("~packages_dir", str(self._packages_dir))
        rospy.set_param("~default_package_name", self._default_package_name)
        rospy.set_param("~default_package_path", resolved_default_path)

        self._latest_octomap = None  # type: Optional[Octomap]
        self._latest_occupied = None  # type: Optional[Marker]
        self._latest_preblocked = None  # type: Optional[Marker]
        self._latest_traversable = None  # type: Optional[Marker]
        self._latest_risk_cost = None  # type: Optional[PointCloud2]

        rospy.Subscriber(octomap_topic, Octomap, self._on_octomap, queue_size=1)
        rospy.Subscriber(occupied_marker_topic, Marker, self._on_occupied, queue_size=1)
        rospy.Subscriber(preblocked_topic, Marker, self._on_preblocked, queue_size=1)
        rospy.Subscriber(traversable_topic, Marker, self._on_traversable, queue_size=1)
        rospy.Subscriber(risk_cost_topic, PointCloud2, self._on_risk_cost, queue_size=1)

        self.octomap_pub = rospy.Publisher(octomap_topic, Octomap, queue_size=1, latch=True)
        self.occupied_pub = rospy.Publisher(occupied_marker_topic, Marker, queue_size=1, latch=True)
        self.preblocked_pub = rospy.Publisher(preblocked_topic, Marker, queue_size=1, latch=True)
        self.traversable_pub = rospy.Publisher(traversable_topic, Marker, queue_size=1, latch=True)
        self.risk_cost_pub = rospy.Publisher(risk_cost_topic, PointCloud2, queue_size=1, latch=True)

        self._meta_service_name = planner_meta_service
        self._export_service_name = planner_export_service

        rospy.Service("~save_package", SaveNavigationMapPackage, self._handle_save_package)
        rospy.Service("~load_package", LoadNavigationMapPackage, self._handle_load_package)
        rospy.Service("~republish", Empty, self._handle_republish)

        if autoload_package_path:
            rospy.Timer(rospy.Duration(1.0), self._autoload_package_once, oneshot=True)
            self._autoload_path = autoload_package_path
        else:
            self._autoload_path = ""

        rospy.loginfo("map_package_manager started. save_service=~save_package load_service=~load_package")

    def _on_octomap(self, msg):
        with self._lock:
            self._latest_octomap = copy.deepcopy(msg)

    def _on_occupied(self, msg):
        if msg.type == Marker.CUBE_LIST:
            with self._lock:
                self._latest_occupied = copy.deepcopy(msg)

    def _on_preblocked(self, msg):
        if msg.type == Marker.CUBE_LIST:
            with self._lock:
                self._latest_preblocked = copy.deepcopy(msg)

    def _on_traversable(self, msg):
        if msg.type == Marker.CUBE_LIST:
            with self._lock:
                self._latest_traversable = copy.deepcopy(msg)

    def _on_risk_cost(self, msg):
        with self._lock:
            self._latest_risk_cost = copy.deepcopy(msg)

    @staticmethod
    def _marker_points_to_numpy(marker):
        return np.array([[p.x, p.y, p.z] for p in marker.points], dtype=np.float32)

    def _make_marker_from_points(self, frame_id, ns, scale, points, color):
        marker = Marker()
        marker.header.frame_id = frame_id
        marker.header.stamp = rospy.Time.now()
        marker.ns = ns
        marker.id = 0
        marker.type = Marker.CUBE_LIST
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = float(scale[0])
        marker.scale.y = float(scale[1])
        marker.scale.z = float(scale[2])
        marker.color.r = color[0]
        marker.color.g = color[1]
        marker.color.b = color[2]
        marker.color.a = color[3]
        for xyz in points:
            pt = Point()
            pt.x = float(xyz[0])
            pt.y = float(xyz[1])
            pt.z = float(xyz[2])
            marker.points.append(pt)
        return marker

    def _call_export_snapshot(self):
        try:
            rospy.wait_for_service(self._export_service_name, timeout=1.0)
            proxy = rospy.ServiceProxy(self._export_service_name, ExportNavigationSnapshot)
            req = ExportNavigationSnapshotRequest()
            req.recompute_layers = True
            result = proxy(req)
            return result.success, result.message, result
        except (rospy.ServiceException, rospy.ROSException) as e:
            return False, str(e), None

    def _call_get_meta(self):
        try:
            rospy.wait_for_service(self._meta_service_name, timeout=1.0)
            proxy = rospy.ServiceProxy(self._meta_service_name, GetNavigationMapMeta)
            result = proxy(GetNavigationMapMetaRequest())
            return result.success, result.message, result
        except (rospy.ServiceException, rospy.ROSException) as e:
            return False, str(e), None

    def _call_save_edits(self, path):
        try:
            rospy.wait_for_service(self._edit_save_service, timeout=1.0)
            proxy = rospy.ServiceProxy(self._edit_save_service, SaveMapEdits)
            req = SaveMapEditsRequest()
            req.path = str(path)
            result = proxy(req)
            return bool(result.success), str(result.message), int(getattr(result, "op_count", 0))
        except (rospy.ServiceException, rospy.ROSException) as e:
            return False, "edit_manager save service unavailable: {}".format(e), 0

    def _call_load_edits(self, path):
        try:
            rospy.wait_for_service(self._edit_load_service, timeout=1.0)
            proxy = rospy.ServiceProxy(self._edit_load_service, LoadMapEdits)
            req = LoadMapEditsRequest()
            req.path = str(path)
            result = proxy(req)
            return bool(result.success), str(result.message), int(getattr(result, "op_count", 0))
        except (rospy.ServiceException, rospy.ROSException) as e:
            return False, "edit_manager load service unavailable: {}".format(e), 0

    def _call_occupied_republish(self):
        try:
            rospy.wait_for_service(self._occupied_republish_service, timeout=0.5)
            proxy = rospy.ServiceProxy(self._occupied_republish_service, Empty)
            proxy()
            return True
        except (rospy.ServiceException, rospy.ROSException):
            return False

    @staticmethod
    def _downsample_points(points, max_points):
        if max_points <= 0 or points.shape[0] <= max_points:
            return points
        stride = int(np.ceil(points.shape[0] / float(max_points)))
        return points[::stride][:max_points]

    def _occupied_marker_from_layers(self, layers_npz, frame_id, resolution):
        if "occupied_points" not in layers_npz:
            return None
        points = layers_npz["occupied_points"]
        if points.size == 0:
            return None
        points = self._downsample_points(points, self._max_occupied_voxels)
        if "occupied_scale" in layers_npz:
            scale = layers_npz["occupied_scale"]
        else:
            scale = np.array([resolution, resolution, resolution], dtype=np.float64)
        occupied_frame = str(layers_npz["occupied_frame_id"][0]) if "occupied_frame_id" in layers_npz else frame_id
        return self._make_marker_from_points(
            occupied_frame, "occupied_voxels", scale, points, (0.95, 0.45, 0.15, 0.95))

    def _schedule_map_refresh_for_web(self):
        """Re-push latched map topics so late rosbridge / Web clients receive layers."""
        def _refresh(_event):
            with self._lock:
                octomap_msg = copy.deepcopy(self._latest_octomap) if self._latest_octomap else None
                occupied_msg = copy.deepcopy(self._latest_occupied) if self._latest_occupied else None
            if octomap_msg is not None:
                octomap_msg.header.stamp = rospy.Time.now()
                self.octomap_pub.publish(octomap_msg)
            if occupied_msg is not None:
                occupied_msg.header.stamp = rospy.Time.now()
                self.occupied_pub.publish(occupied_msg)
            self._call_occupied_republish()

        rospy.Timer(rospy.Duration(0.35), _refresh, oneshot=True)

    def _resolve_package_path(self, raw: str) -> Path:
        """
        把外部传入的 ``package_path`` 解析成磁盘上的目录路径。

        规则（按优先级）：
          1. 空串 → `<packages_dir>/<default_package_name>`，便于 RViz/rqt 一键保存
          2. `~` 与环境变量展开
          3. 已是绝对路径或包含路径分隔符（`/`、`\\`）→ 视为完整/相对路径直接使用
          4. 纯名称（不含分隔符）→ 解析到 `<packages_dir>/<name>` 下；
             这样用户在 Web/rqt 输入 `office` 等同于 `~/GeoNav3D/maps/packages/office`。
        """
        if not raw:
            return self._packages_dir / self._default_package_name
        expanded = os.path.expanduser(os.path.expandvars(raw))
        if os.path.isabs(expanded) or os.sep in expanded or "/" in expanded:
            return Path(expanded)
        return self._packages_dir / expanded

    def _update_latest_symlink(self, target: Path) -> Optional[Path]:
        """
        保存成功后，把 ``<packages_dir>/<latest_symlink_name>`` 指向最新地图包。
        仅当目标在 ``packages_dir`` 下且名称不是 latest 自身时才更新，
        否则会创建递归链接。
        """
        try:
            target_resolved = target.resolve()
            if not target_resolved.is_dir():
                return None
            if self._packages_dir.resolve() not in target_resolved.parents:
                # 目标不在 packages_dir 下，不维护 latest 链接，保留用户自定义路径
                return None
            if target_resolved.name == self._latest_symlink_name:
                return None
            link_path = self._packages_dir / self._latest_symlink_name
            # 用相对路径，使得 packages_dir 整目录可搬迁
            relative = os.path.relpath(target_resolved, self._packages_dir)
            temp_link = self._packages_dir / (
                ".{}.link-{}".format(self._latest_symlink_name, int(time.time() * 1e6)))
            os.symlink(relative, temp_link)
            # Same-directory rename keeps readers from observing a missing or
            # half-created latest pointer.
            os.replace(str(temp_link), str(link_path))
            rospy.loginfo("Updated %s -> %s", link_path, relative)
            return link_path
        except OSError as exc:
            try:
                if 'temp_link' in locals() and temp_link.is_symlink():
                    temp_link.unlink()
            except OSError:
                pass
            rospy.logwarn("Failed updating latest symlink: %s", exc)
            return None

    @staticmethod
    def _sha256(path: Path) -> str:
        digest = hashlib.sha256()
        with path.open("rb") as stream:
            for block in iter(lambda: stream.read(1024 * 1024), b""):
                digest.update(block)
        return digest.hexdigest()

    def _verify_manifest(self, package_dir: Path, meta: dict) -> None:
        """校验 v2 地图包；旧包没有 checksums 时保持向后兼容。"""
        checksums = meta.get("checksums", {}) if isinstance(meta, dict) else {}
        if not checksums:
            return
        for filename, expected in checksums.items():
            path = package_dir / str(filename)
            if path.parent.resolve() != package_dir.resolve() or not path.is_file():
                raise ValueError("manifest file missing: {}".format(path))
            actual = self._sha256(path)
            if actual != str(expected):
                raise ValueError("checksum mismatch: {}".format(filename))

    def _handle_save_package(self, req):
        res = SaveNavigationMapPackageResponse()

        export_ok, export_msg, export_result = self._call_export_snapshot()
        if not export_ok or export_result is None:
            res.success = False
            res.message = export_msg
            return res

        meta_ok, meta_msg, meta = self._call_get_meta()
        if not meta_ok or meta is None:
            res.success = False
            res.message = meta_msg
            return res

        with self._lock:
            octomap_msg = self._latest_octomap
            preblocked_msg = self._latest_preblocked
            traversable_msg = self._latest_traversable
            risk_cost_msg = self._latest_risk_cost

        for name, msg in [("octomap", octomap_msg), ("preblocked", preblocked_msg),
                          ("traversable", traversable_msg), ("risk_cost", risk_cost_msg)]:
            if msg is None:
                res.success = False
                res.message = "{} message not received yet".format(name)
                return res

        final_package_dir = self._resolve_package_path(req.package_path)
        if final_package_dir.exists() and not req.overwrite:
            res.success = False
            res.message = "package path already exists: {}".format(final_package_dir)
            return res
        final_package_dir.parent.mkdir(parents=True, exist_ok=True)
        staging_dir = final_package_dir.parent / (
            ".{}.staging-{}-{}".format(final_package_dir.name, os.getpid(), int(time.time() * 1e6)))
        if staging_dir.exists():
            shutil.rmtree(str(staging_dir))
        staging_dir.mkdir(parents=True, exist_ok=False)
        # 所有文件先写入同目录 staging 包，最后一次性切换目录；导航永远不会
        # 看到只写了一半的 npz/yaml。旧版本保留为 .backup-*，便于现场回滚。
        package_dir = staging_dir

        octomap_file = package_dir / "octomap_msg.npz"
        layers_file = package_dir / "layers.npz"
        meta_file = package_dir / "meta.yaml"

        np.savez_compressed(
            str(octomap_file),
            binary=np.array([octomap_msg.binary], dtype=np.bool_),
            octomap_id=np.array([octomap_msg.id]),
            resolution=np.array([octomap_msg.resolution], dtype=np.float64),
            frame_id=np.array([octomap_msg.header.frame_id]),
            data=np.array(list(octomap_msg.data), dtype=np.int8),
        )

        preblocked_points = self._marker_points_to_numpy(preblocked_msg)
        traversable_points = self._marker_points_to_numpy(traversable_msg)
        risk_records = list(pc2.read_points(risk_cost_msg, field_names=("x", "y", "z", "intensity"), skip_nans=True))
        risk_points = np.array([[r[0], r[1], r[2], r[3]] for r in risk_records], dtype=np.float32) if risk_records else np.empty((0, 4), dtype=np.float32)

        with self._lock:
            occupied_msg = copy.deepcopy(self._latest_occupied) if self._latest_occupied else None
        occupied_points = (
            self._downsample_points(
                self._marker_points_to_numpy(occupied_msg), self._max_occupied_voxels
            )
            if occupied_msg is not None and occupied_msg.points
            else np.empty((0, 3), dtype=np.float32)
        )

        layers_kwargs = dict(
            preblocked_points=preblocked_points,
            preblocked_scale=np.array([preblocked_msg.scale.x, preblocked_msg.scale.y, preblocked_msg.scale.z], dtype=np.float64),
            preblocked_frame_id=np.array([preblocked_msg.header.frame_id]),
            traversable_points=traversable_points,
            traversable_scale=np.array([traversable_msg.scale.x, traversable_msg.scale.y, traversable_msg.scale.z], dtype=np.float64),
            traversable_frame_id=np.array([traversable_msg.header.frame_id]),
            risk_points=risk_points[:, :3] if risk_points.size else np.empty((0, 3), dtype=np.float32),
            risk_intensity=risk_points[:, 3] if risk_points.size else np.empty((0,), dtype=np.float32),
            risk_frame_id=np.array([risk_cost_msg.header.frame_id]),
        )
        if occupied_points.size:
            layers_kwargs["occupied_points"] = occupied_points
            layers_kwargs["occupied_scale"] = np.array(
                [occupied_msg.scale.x, occupied_msg.scale.y, occupied_msg.scale.z], dtype=np.float64
            )
            layers_kwargs["occupied_frame_id"] = np.array([occupied_msg.header.frame_id])

        np.savez_compressed(str(layers_file), **layers_kwargs)

        edits_path = package_dir / self._edits_filename
        edits_saved_ok, edits_msg, edits_op_count = self._call_save_edits(edits_path)
        if not edits_saved_ok:
            rospy.logwarn(
                "Map edit overlay not persisted (continuing without edits.yaml): %s",
                edits_msg,
            )

        meta_yaml = {
            "schema_version": 2,
            "package_created_unix": float(time.time()),
            "map_id": meta.map_id,
            "frame_id": meta.frame_id,
            "resolution": meta.resolution,
            "octomap_file": octomap_file.name,
            "layers_file": layers_file.name,
            "edits_file": edits_path.name if edits_saved_ok else "",
            "edit_overlay_enabled": bool(edits_saved_ok),
            "edit_overlay_op_count": int(edits_op_count),
            "pcd_source": self._pcd_source,
            "source_world_file": meta.source_world_file,
            "snapshot_stamp": {
                "sec": int(export_result.snapshot_stamp.secs),
                "nanosec": int(export_result.snapshot_stamp.nsecs),
            },
            "bounds": {
                "min": [meta.min_bound.x, meta.min_bound.y, meta.min_bound.z],
                "max": [meta.max_bound.x, meta.max_bound.y, meta.max_bound.z],
            },
            "planner": {
                "robot_radius": meta.robot_radius,
                "snap_search_radius_cells": meta.snap_search_radius_cells,
                "require_ground_support": meta.require_ground_support,
                "strict_direct_ground_support": meta.strict_direct_ground_support,
                "ground_support_xy_radius_cells": meta.ground_support_xy_radius_cells,
                "ground_support_depth_cells": meta.ground_support_depth_cells,
                "enable_preblocked_costmap": meta.enable_preblocked_costmap,
                "preblocked_costmap_radius_cells": meta.preblocked_costmap_radius_cells,
                "preblocked_costmap_weight": meta.preblocked_costmap_weight,
            },
            "layers": {
                "preblocked_count": int(preblocked_points.shape[0]),
                "traversable_count": int(traversable_points.shape[0]),
                "risk_cost_count": int(risk_points.shape[0]) if risk_points.size else 0,
                "occupied_count": int(occupied_points.shape[0]),
            },
        }

        checksum_files = [octomap_file.name, layers_file.name]
        if edits_saved_ok:
            checksum_files.append(edits_path.name)
        meta_yaml["checksums"] = {
            filename: self._sha256(package_dir / filename) for filename in checksum_files
        }

        with meta_file.open("w", encoding="utf-8") as f:
            yaml.safe_dump(meta_yaml, f, sort_keys=False, allow_unicode=True)

        backup_path = None
        try:
            if final_package_dir.exists() or final_package_dir.is_symlink():
                backup_path = final_package_dir.parent / (
                    ".{}.backup-{}".format(final_package_dir.name, int(time.time() * 1e6)))
                os.replace(str(final_package_dir), str(backup_path))
            os.replace(str(staging_dir), str(final_package_dir))
        except OSError as exc:
            # A failed second rename must not leave the robot with no package.
            if (not final_package_dir.exists() and backup_path is not None and
                    backup_path.exists()):
                try:
                    os.replace(str(backup_path), str(final_package_dir))
                except OSError as rollback_exc:
                    rospy.logerr("Map package rollback failed: %s", rollback_exc)
            if staging_dir.exists():
                shutil.rmtree(str(staging_dir), ignore_errors=True)
            res.success = False
            res.message = "atomic map package switch failed: {}".format(exc)
            return res
        link_path = self._update_latest_symlink(final_package_dir)

        res.success = True
        if link_path:
            res.message = "map package saved (latest symlink updated: {})".format(link_path)
        else:
            res.message = "map package saved"
        if backup_path:
            res.message += "; previous package kept at {}".format(backup_path)
        res.manifest_path = str(final_package_dir / meta_file.name)
        return res

    def _handle_republish(self, _req):
        """Re-send latched map topics (for Web/rosbridge clients that connect late)."""
        with self._lock:
            octomap_msg = copy.deepcopy(self._latest_octomap) if self._latest_octomap else None
            preblocked_msg = copy.deepcopy(self._latest_preblocked) if self._latest_preblocked else None
            traversable_msg = copy.deepcopy(self._latest_traversable) if self._latest_traversable else None
            risk_msg = copy.deepcopy(self._latest_risk_cost) if self._latest_risk_cost else None

        published = []
        with self._lock:
            occupied_msg = copy.deepcopy(self._latest_occupied) if self._latest_occupied else None

        if octomap_msg is not None:
            octomap_msg.header.stamp = rospy.Time.now()
            self.octomap_pub.publish(octomap_msg)
            published.append("octomap")
        if occupied_msg is not None:
            occupied_msg.header.stamp = rospy.Time.now()
            self.occupied_pub.publish(occupied_msg)
            published.append("occupied")
        if preblocked_msg is not None:
            preblocked_msg.header.stamp = rospy.Time.now()
            self.preblocked_pub.publish(preblocked_msg)
            published.append("preblocked")
        if traversable_msg is not None:
            traversable_msg.header.stamp = rospy.Time.now()
            self.traversable_pub.publish(traversable_msg)
            published.append("traversable")
        if risk_msg is not None:
            risk_msg.header.stamp = rospy.Time.now()
            self.risk_cost_pub.publish(risk_msg)
            published.append("risk")

        if published:
            rospy.loginfo("Republished map layers for Web: %s", ", ".join(published))
        else:
            rospy.logwarn("Republish requested but no map data cached yet")
        self._call_occupied_republish()
        return EmptyResponse()

    def _handle_load_package(self, req):
        res = LoadNavigationMapPackageResponse()
        success, message, map_id = self._load_package(req.package_path)
        res.success = success
        res.message = message
        res.map_id = map_id
        return res

    def _autoload_package_once(self, event):
        if not self._autoload_path:
            return
        success, message, map_id = self._load_package(self._autoload_path)
        if success:
            rospy.loginfo("Autoloaded map package: %s map_id=%s", self._autoload_path, map_id)
        else:
            rospy.logerr("Failed to autoload map package %s: %s", self._autoload_path, message)

    def _load_package(self, package_path):
        package_dir = self._resolve_package_path(package_path)
        meta_file = package_dir / "meta.yaml"
        if not meta_file.exists():
            return False, "meta file not found: {}".format(meta_file), ""

        with meta_file.open("r", encoding="utf-8") as f:
            meta = yaml.safe_load(f)

        if not isinstance(meta, dict):
            return False, "invalid map manifest: {}".format(meta_file), ""
        try:
            self._verify_manifest(package_dir, meta)
        except (OSError, ValueError) as exc:
            return False, "map package integrity check failed: {}".format(exc), ""

        octomap_npz = np.load(str(package_dir / meta["octomap_file"]), allow_pickle=False)
        layers_npz = np.load(str(package_dir / meta["layers_file"]), allow_pickle=False)

        octomap_msg = Octomap()
        octomap_msg.header.frame_id = str(octomap_npz["frame_id"][0])
        octomap_msg.header.stamp = rospy.Time.now()
        octomap_msg.binary = bool(octomap_npz["binary"][0])
        octomap_msg.id = str(octomap_npz["octomap_id"][0])
        octomap_msg.resolution = float(octomap_npz["resolution"][0])
        octomap_msg.data = octomap_npz["data"].astype(np.int8).tolist()

        preblocked_msg = self._make_marker_from_points(
            str(layers_npz["preblocked_frame_id"][0]), "preblocked_cells",
            layers_npz["preblocked_scale"], layers_npz["preblocked_points"],
            (0.15, 0.35, 1.0, 0.95))
        traversable_msg = self._make_marker_from_points(
            str(layers_npz["traversable_frame_id"][0]), "traversable_cells",
            layers_npz["traversable_scale"], layers_npz["traversable_points"],
            (0.20, 0.95, 0.55, 0.55))

        risk_points = layers_npz["risk_points"]
        risk_intensity = layers_npz["risk_intensity"]
        risk_header = rospy.Header()
        risk_header.frame_id = str(layers_npz["risk_frame_id"][0])
        risk_header.stamp = rospy.Time.now()
        fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        cloud_data = [(float(p[0]), float(p[1]), float(p[2]), float(i))
                      for p, i in zip(risk_points, risk_intensity)]
        risk_msg = pc2.create_cloud(risk_header, fields, cloud_data)

        occupied_msg = self._occupied_marker_from_layers(
            layers_npz, octomap_msg.header.frame_id, float(octomap_msg.resolution)
        )

        with self._lock:
            self._latest_octomap = copy.deepcopy(octomap_msg)
            self._latest_preblocked = copy.deepcopy(preblocked_msg)
            self._latest_traversable = copy.deepcopy(traversable_msg)
            self._latest_risk_cost = copy.deepcopy(risk_msg)
            if occupied_msg is not None:
                self._latest_occupied = copy.deepcopy(occupied_msg)

        self.octomap_pub.publish(octomap_msg)
        if occupied_msg is not None:
            self.occupied_pub.publish(occupied_msg)
        self.preblocked_pub.publish(preblocked_msg)
        self.traversable_pub.publish(traversable_msg)
        self.risk_cost_pub.publish(risk_msg)
        self._schedule_map_refresh_for_web()

        edits_filename = meta.get("edits_file", "") if isinstance(meta, dict) else ""
        if edits_filename:
            edits_path = package_dir / edits_filename
            if edits_path.exists():
                ok, edits_msg, op_count = self._call_load_edits(edits_path)
                if ok:
                    rospy.loginfo(
                        "Restored edit overlay: %d ops from %s", op_count, edits_path
                    )
                else:
                    rospy.logwarn(
                        "Failed to restore edit overlay from %s: %s",
                        edits_path,
                        edits_msg,
                    )

        return True, "map package loaded", str(meta.get("map_id", ""))


def main():
    rospy.init_node("map_package_manager")
    MapPackageManager()
    rospy.spin()


if __name__ == "__main__":
    main()
