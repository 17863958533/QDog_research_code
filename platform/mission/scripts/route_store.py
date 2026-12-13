"""Named waypoint definitions stored beside the immutable map they belong to."""
import datetime
import json
import os
import re
import uuid


def transform_points(points, matrix, inverse=False):
    """Apply the frozen rigid T_map_odom, preserving waypoint attributes."""
    result = []
    for point in points:
        xyz = [float(point[key]) for key in ("x", "y", "z")]
        if inverse:
            xyz = [xyz[i] - float(matrix[i][3]) for i in range(3)]
            xyz = [sum(float(matrix[j][i]) * xyz[j] for j in range(3)) for i in range(3)]
        else:
            xyz = [sum(float(matrix[i][j]) * xyz[j] for j in range(3)) + float(matrix[i][3]) for i in range(3)]
        result.append(dict(point, **dict(zip(("x", "y", "z"), xyz))))
    return result


class RouteStore:
    def __init__(self, maps):
        self.maps = maps

    def _path(self, map_id, route_id):
        if not isinstance(route_id, str) or not re.fullmatch(r"route-[0-9a-f]{16}", route_id):
            raise ValueError("路线编号不对")
        return self.maps._folder(map_id) / "routes" / (route_id + ".json")

    @staticmethod
    def _name(name):
        if not isinstance(name, str) or not name.strip() or len(name.strip()) > 80:
            raise ValueError("路线名称需要 1 到 80 个字符")
        return name.strip()

    @staticmethod
    def summary(document, revision):
        return {"id": document["id"], "name": document["name"],
                "map_id": document["map_id"], "map_revision": document["map_revision"],
                "point_count": len(document["waypoints"]), "updated_at": document["updated_at"],
                "revision_match": document["map_revision"] == revision}

    def list(self, map_id):
        with self.maps.lock:
            meta = self.maps.metadata(map_id)
            rows = [self.summary(self._read(path), meta["revision"])
                    for path in (self.maps._folder(map_id) / "routes").glob("route-*.json")]
        return sorted(rows, key=lambda item: item["updated_at"], reverse=True)

    @staticmethod
    def _read(path):
        try:
            document = json.loads(path.read_text(encoding="utf-8"))
        except FileNotFoundError:
            raise ValueError("路线不存在")
        if document.get("schema") != "qdog.route/1" or document.get("frame") != "map":
            raise ValueError("路线文件格式不对")
        return document

    def load(self, map_id, route_id, require_revision=True):
        with self.maps.lock:
            meta = self.maps.metadata(map_id)
            document = self._read(self._path(map_id, route_id))
            if document["id"] != route_id or document["map_id"] != map_id:
                raise ValueError("路线与地图不匹配")
            if require_revision and document["map_revision"] != meta["revision"]:
                raise ValueError("地图版本已变化，原路线保留，请在当前地图重新设点")
            return document

    def _write(self, document):
        path = self._path(document["map_id"], document["id"])
        path.parent.mkdir(exist_ok=True)
        temp = path.with_suffix(".json.tmp")
        with temp.open("w", encoding="utf-8", newline="\n") as out:
            json.dump(document, out, ensure_ascii=False, indent=2, allow_nan=False)
            out.flush()
            os.fsync(out.fileno())
        temp.replace(path)

    def save(self, map_id, revision, name, points, route_id=None):
        with self.maps.lock:
            meta = self.maps.metadata(map_id)
            if revision != meta["revision"]:
                raise ValueError("地图版本已变化，请重新加载地图")
            if not points:
                raise ValueError("先添加导航点再保存路线")
            now = datetime.datetime.now(datetime.timezone.utc).isoformat()
            previous = self.load(map_id, route_id) if route_id else None
            document = {"schema": "qdog.route/1", "id": route_id or "route-" + uuid.uuid4().hex[:16],
                        "name": self._name(name), "map_id": map_id, "map_revision": revision,
                        "frame": "map", "waypoints": points,
                        "created_at": previous["created_at"] if previous else now, "updated_at": now}
            self._write(document)
            return document

    def rename(self, map_id, route_id, name):
        with self.maps.lock:
            document = self.load(map_id, route_id, require_revision=False)
            document["name"] = self._name(name)
            document["updated_at"] = datetime.datetime.now(datetime.timezone.utc).isoformat()
            self._write(document)
            return document

    def delete(self, map_id, route_id):
        with self.maps.lock:
            self.load(map_id, route_id, require_revision=False)
            self._path(map_id, route_id).unlink()
