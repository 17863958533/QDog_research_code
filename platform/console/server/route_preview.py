"""Read saved route geometry for the map library preview."""
import json
import re
from pathlib import Path

from map_catalog import MAP_ID

ROUTE_ID = re.compile(r"route-[0-9a-f]{16}\Z")


def read_route(catalog, map_id, route_id):
    if not MAP_ID.fullmatch(map_id) or not ROUTE_ID.fullmatch(route_id):
        raise ValueError("路线编号不对")
    catalog.info(map_id)
    folder = Path(catalog.root) / map_id / "routes"
    path = folder / (route_id + ".json")
    if folder.is_symlink() or path.is_symlink():
        raise ValueError("路线文件不能是符号链接")
    document = json.loads(path.read_text(encoding="utf-8"))
    if (document.get("schema") != "qdog.route/1" or document.get("frame") != "map"
            or document.get("id") != route_id or document.get("map_id") != map_id):
        raise ValueError("路线与地图不匹配")
    return document
