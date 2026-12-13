"""Read-only presentation of the real QDog map library for Qdog-App."""

import json
import os
import re
import struct
from datetime import datetime, timezone


MAP_ID = re.compile(r"map-[0-9a-f]{16}\Z")
MAX_PREVIEW_POINTS = 120_000


class SavedMapCatalog:
    def __init__(self, root):
        self.root = root

    def _paths(self, map_id):
        if not MAP_ID.fullmatch(map_id):
            raise ValueError("地图编号不对")
        folder = os.path.join(self.root, map_id)
        metadata, cloud = os.path.join(folder, "metadata.json"), os.path.join(folder, "cloud.pcd")
        if any(os.path.islink(path) for path in (folder, metadata, cloud)):
            raise ValueError("地图文件不能是符号链接")
        return metadata, cloud

    def info(self, map_id):
        metadata_file, cloud_file = self._paths(map_id)
        try:
            with open(metadata_file, encoding="utf-8") as handle:
                metadata = json.load(handle)
        except FileNotFoundError:
            raise
        except (OSError, ValueError) as exc:
            raise ValueError(f"地图 {map_id} 的元数据读取失败：{exc}") from exc
        if metadata.get("id") != map_id or metadata.get("frame") != "map" or type(metadata.get("points")) is not int:
            raise ValueError(f"地图 {map_id} 的元数据无效")
        if metadata.get("archived"):
            raise ValueError(f"地图 {map_id} 已归档")
        cloud_stat = os.stat(cloud_file)
        modified = max(os.stat(metadata_file).st_mtime, cloud_stat.st_mtime)
        return {
            "id": map_id,
            "name": metadata.get("name") or map_id,
            "points": metadata["points"],
            "frame": metadata["frame"],
            "modified_at": datetime.fromtimestamp(modified, timezone.utc).isoformat(),
            "size_bytes": cloud_stat.st_size,
            "metadata": metadata,
        }

    def list_maps(self):
        result = []
        with os.scandir(self.root) as entries:
            for entry in entries:
                if entry.is_dir(follow_symlinks=False) and MAP_ID.fullmatch(entry.name):
                    try:
                        item = self.info(entry.name)
                    except FileNotFoundError as exc:
                        raise ValueError(f"地图 {entry.name} 文件不完整：{exc}") from exc
                    item.pop("metadata")
                    result.append(item)
        return sorted(result, key=lambda row: row["modified_at"], reverse=True)

    def preview(self, map_id):
        """Return QXYZ + point count + packed XYZ float32, sampled from binary PCD."""
        _, cloud_file = self._paths(map_id)
        with open(cloud_file, "rb") as handle:
            header = {}
            while True:
                line = handle.readline()
                if not line:
                    raise ValueError("PCD 文件缺少 DATA binary")
                key, _, value = line.strip().partition(b" ")
                if key and not key.startswith(b"#"):
                    header[key.decode("ascii")] = value.decode("ascii")
                if key == b"DATA":
                    break
            fields = header["FIELDS"].split()
            if (header["DATA"] != "binary" or
                    header["SIZE"].split() != ["4"] * len(fields) or
                    header["TYPE"].split() != ["F"] * len(fields) or
                    header["COUNT"].split() != ["1"] * len(fields)):
                raise ValueError("仅支持 float32 binary PCD 地图")
            point_count = int(header["POINTS"])
            stride = 4 * len(fields)
            indices = [fields.index(axis) * 4 for axis in ("x", "y", "z")]
            raw = handle.read(point_count * stride)
        if len(raw) != point_count * stride:
            raise ValueError("PCD 点云数据不完整")
        step = max(1, (point_count + MAX_PREVIEW_POINTS - 1) // MAX_PREVIEW_POINTS)
        samples = range(0, point_count, step)
        packet = bytearray(8 + 12 * len(samples))
        struct.pack_into("<4sI", packet, 0, b"QXYZ", len(samples))
        for output, index in enumerate(samples):
            offset = index * stride
            xyz = [struct.unpack_from("<f", raw, offset + axis)[0] for axis in indices]
            struct.pack_into("<fff", packet, 8 + output * 12, *xyz)
        return bytes(packet)
