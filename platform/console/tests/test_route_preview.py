import json
import tempfile
import unittest
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'server'))
from server.route_preview import read_route


class RoutePreviewTests(unittest.TestCase):
    def test_reads_existing_map_route_without_changing_it(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            map_id = 'map-' + '1' * 16
            route_id = 'route-' + '2' * 16
            folder = root / map_id
            (folder / 'routes').mkdir(parents=True)
            data = {'schema': 'qdog.route/1', 'frame': 'map', 'id': route_id,
                    'map_id': map_id, 'waypoints': [{'x': 1, 'y': 2, 'z': 3, 'kind': 'pass', 'dwell_s': 0}]}
            path = folder / 'routes' / (route_id + '.json')
            raw = json.dumps(data)
            path.write_text(raw)
            class Catalog:
                def __init__(self): self.root = root
                def info(self, selected):
                    if selected != map_id: raise ValueError('wrong map')
            self.assertEqual(read_route(Catalog(), map_id, route_id), data)
            self.assertEqual(path.read_text(), raw)
            with self.assertRaisesRegex(ValueError, '编号'):
                read_route(Catalog(), '../outside', route_id)


if __name__ == '__main__':
    unittest.main()
