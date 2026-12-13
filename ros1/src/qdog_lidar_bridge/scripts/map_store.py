"""Versioned ground-frame maps with bounded RAM and atomic disk snapshots.

No ROS or chassis interfaces. Each saved map is immutable; archiving never
removes its files. SQLite is the mapping accumulator, not a Python point list.
"""
import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import sqlite3
import threading
import uuid

import numpy as np


def pose_matrix(x=0., y=0., z=0., yaw=0.):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, z], [0, 0, 0, 1.]])


DESCRIPTOR_VERSION = 2
MAX_PLACE_DESCRIPTORS = 600


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def structure_points(points):
    """Points that can constrain a ground pose.

    Ground is removed. A dominant high horizontal slab (an indoor ceiling) is
    removed when walls or trunks remain. Trees and facades stay, because their
    height is spread across many bins. A lone thin slab is rejected.
    """
    raw = np.asarray(points, dtype=np.float64)
    if raw.ndim != 2 or raw.shape[1] < 3 or not len(raw):
        return np.zeros((0, 3), np.float64)
    p = raw[:, :3]
    p = p[np.isfinite(p).all(axis=1)]
    p = p[(p[:, 2] > .25) & (p[:, 2] < 12.)]
    if len(p) < 150:
        return p
    # 0.2 m bins. A ceiling is a dense band above the walls with empty space
    # above it. The top of a wall is not, because the bins below it are just
    # as full and the cloud does not stop there.
    hist = np.bincount(np.clip(np.floor(p[:, 2]/.2).astype(int), 0, 39), minlength=40)
    high = hist[12:]
    if int(high.sum()) >= 400:
        peak = 12+int(np.argmax(high))
        below = hist[5:12]
        below_mean = float(below.mean()) if np.any(below) else 0.
        tail = int(hist[min(39, peak+3)])
        if below_mean > 0 and hist[peak] >= max(400, 2.2*below_mean) and tail <= .45*hist[peak]:
            center = (peak+.5)*.2
            kept = p[p[:, 2] < center-.4]
            if len(kept) >= 150:
                return kept
    if float(np.std(p[:, 2])) < .12:
        return np.zeros((0, 3), np.float64)
    return p


def scan_context(points, centre, rings=20, sectors=60, radius=30.):
    """Ring/sector maximum structure height. Yaw is recovered by rolling sectors.

    Floor and a dominant ceiling slab are excluded first, so indoor ceilings do
    not look identical and outdoor trunks remain. This is only a place prior.
    """
    p = structure_points(points)
    result = np.zeros((rings, sectors), dtype=np.float32)
    if not len(p):
        return result
    centre = np.asarray(centre, dtype=float).reshape(-1)
    local = p.copy()
    local[:, :2] -= centre[:2]
    r = np.hypot(local[:, 0], local[:, 1])
    keep = (r > .3) & (r < radius)
    local, r = local[keep], r[keep]
    if len(local):
        i = np.minimum(rings-1, (r/radius*rings).astype(int))
        j = ((np.arctan2(local[:, 1], local[:, 0]) % (2*math.pi))/(2*math.pi)*sectors).astype(int) % sectors
        np.maximum.at(result, (i, j), local[:, 2]+1.)
    return result


def context_candidates(query, descriptors, max_candidates=8):
    desc = np.asarray(descriptors, dtype=np.float32)
    if desc.ndim == 2:
        desc = desc.reshape((1,)+desc.shape)
    query = np.asarray(query, dtype=np.float32)
    if desc.ndim != 3 or not len(desc) or query.shape != desc.shape[1:]:
        return []
    norm = float(np.linalg.norm(query))
    if norm < 1 or int(np.count_nonzero(query)) < 30:
        return []
    sectors = query.shape[1]
    denominator = norm*np.linalg.norm(desc.reshape(len(desc), -1), axis=1)
    rolled = np.stack([np.roll(query, shift, axis=1) for shift in range(sectors)], axis=0)
    dots = np.tensordot(rolled, desc, axes=([1, 2], [1, 2]))
    scores = np.full((sectors, len(desc)), -1., dtype=np.float64)
    valid = denominator >= 1
    scores[:, valid] = dots[:, valid]/denominator[valid]
    shift = np.argmax(scores, axis=0)
    best = scores[shift, np.arange(len(desc))]
    order = np.argsort(-best)[:max_candidates]
    return [{'index': int(index), 'score': float(best[index]), 'yaw': float(shift[index]*2*math.pi/sectors)}
            for index in order if best[index] >= 0]


def alignment_seed(place_x, place_y, phi, center):
    """Map-from-odom translation that puts the live robot at place_x/place_y.

    phi rotates the odom cloud into the map. Height stays in the ground frame.
    """
    center = np.asarray(center, dtype=float).reshape(-1)
    c, s = math.cos(phi), math.sin(phi)
    cx, cy = float(center[0]), float(center[1])
    return [float(place_x-(c*cx-s*cy)), float(place_y-(s*cx+c*cy)), 0., float(phi)]


def localization_candidates(poses, descriptors, live_points, live_center, click=None, live_yaw=0., limit=5):
    """Initial map-from-odom poses.

    A click is one seed: the drawn heading minus the current odom heading.
    A scan compares one place with the path and uses the sector angle, not the
    heading the robot had while mapping. Nearby keyframes are not extra seeds.
    """
    poses = np.asarray(poses, dtype=float).reshape(-1, 4) if len(np.asarray(poses)) else np.zeros((0, 4))
    center = np.asarray(live_center, dtype=float).reshape(-1)
    if click is not None:
        phi = wrap_angle(float(click['yaw'])-float(live_yaw))
        return [{'pose': alignment_seed(float(click['x']), float(click['y']), phi, center), 'source': 'manual_initial'}]
    if not len(poses):
        return []
    found = context_candidates(scan_context(live_points, center), descriptors, max(limit*3, 8))
    seeds, places = [], []
    for candidate in found:
        if candidate['score'] < .45:
            continue
        place = poses[candidate['index']]
        if any(np.linalg.norm(place[:2]-previous) < 2. for previous in places):
            continue
        places.append(place[:2])
        seeds.append({'pose': alignment_seed(float(place[0]), float(place[1]), float(candidate['yaw']), center),
                      'source': 'scan_context:%d' % candidate['index']})
        if len(seeds) >= limit:
            break
    return seeds


def build_place_descriptors(points, keyframes, spacing=2.):
    """One descriptor per few metres, cut from the saved cloud around that place."""
    xyz = np.asarray(points, dtype=np.float64)
    xyz = xyz[:, :3] if xyz.ndim == 2 and xyz.shape[1] >= 3 else np.zeros((0, 3))
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    chosen = []
    for frame in keyframes:
        position = np.asarray(frame['position'], dtype=float).reshape(3)
        if chosen and np.linalg.norm(position[:2]-chosen[-1][0][:2]) < spacing:
            continue
        chosen.append((position, float(frame['yaw'])))
        if len(chosen) >= MAX_PLACE_DESCRIPTORS:
            break
    if not len(xyz) or not chosen:
        return np.zeros((0, 20, 60), np.float32), np.zeros((0, 4), np.float64)
    descriptors, poses = [], []
    for position, yaw in chosen:
        crop = xyz[np.hypot(xyz[:, 0]-position[0], xyz[:, 1]-position[1]) < 30.]
        if len(crop) > 20000:
            crop = crop[np.linspace(0, len(crop)-1, 20000, dtype=int)]
        descriptors.append(scan_context(crop, position))
        poses.append([position[0], position[1], position[2], yaw])
    return np.asarray(descriptors, np.float32), np.asarray(poses, np.float64)


def write_pcd(path, points):
    points = np.asarray(points, np.float32).reshape(-1, 4)
    with Path(path).open('wb') as out:
        out.write(pcd_header(len(points)))
        out.write(points.astype('<f4', copy=False).tobytes())


def pcd_header(count):
    return ('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n'
            'TYPE F F F F\nCOUNT 1 1 1 1\nWIDTH %d\nHEIGHT 1\n'
            'VIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA binary\n' % (count, count)).encode('ascii')


class MapStore:
    MAX_POINTS = 2000000
    MAX_KEYFRAMES = 600

    def __init__(self, root, voxel=.10):
        self.root = Path(root).resolve()
        self.root.mkdir(parents=True, exist_ok=True)
        self.voxel = voxel
        self.lock = threading.RLock()
        self.capture = None
        self.db = None
        self.keyframes = []
        self.count = 0
        self.accepted_frames = 0
        self.capped = False
        self.first_pose = None

    def _folder(self, map_id):
        if not isinstance(map_id, str) or not re.fullmatch(r'map-[0-9a-f]{16}', map_id):
            raise ValueError('无效地图ID')
        folder = self.root/map_id
        if folder.is_symlink() or folder.resolve().parent != self.root:
            raise ValueError('地图路径无效')
        return folder

    def begin(self):
        with self.lock:
            if shutil.disk_usage(self.root).free < 256*1024*1024:
                raise ValueError('地图磁盘空间不足，未开始新采集')
            if self.db:
                self.db.close()
            self.capture = self.root/('capture-'+uuid.uuid4().hex[:16])
            self.capture.mkdir()
            self.db = sqlite3.connect(str(self.capture/'points.sqlite'), check_same_thread=False)
            self.db.executescript('PRAGMA journal_mode=WAL; PRAGMA synchronous=NORMAL; PRAGMA cache_size=-4096;'
                                  'CREATE TABLE points(kx INTEGER,ky INTEGER,kz INTEGER,x REAL,y REAL,z REAL,i REAL,'
                                  'PRIMARY KEY(kx,ky,kz)) WITHOUT ROWID;')
            self.count, self.keyframes, self.accepted_frames, self.capped = 0, [], 0, False
            self.first_pose = None

    def ingest(self, points, base_pose):
        p = np.asarray(points, dtype=np.float32).reshape(-1, 4)
        if len(p) > 60000:
            p = p[np.linspace(0, len(p)-1, 60000, dtype=int)]
        p = p[np.isfinite(p).all(axis=1) & (np.abs(p[:, :3]) < 10000).all(axis=1)]
        with self.lock:
            if self.db is None or not len(p):
                return
            keys = np.floor(p[:, :3]/self.voxel).astype(np.int32)
            offset = 0
            while offset < len(p) and self.count < self.MAX_POINTS:
                end = offset+min(4096, self.MAX_POINTS-self.count)
                rows = ((int(k[0]), int(k[1]), int(k[2]), *map(float, v)) for k, v in zip(keys[offset:end], p[offset:end]))
                before = self.db.total_changes
                self.db.executemany('INSERT OR IGNORE INTO points VALUES(?,?,?,?,?,?,?)', rows)
                self.count += self.db.total_changes-before
                offset = end
            self.db.commit()
            self.capped = self.count >= self.MAX_POINTS
            self.accepted_frames += 1
            pose = np.asarray(base_pose, dtype=float)
            if self.first_pose is None:
                self.first_pose = pose.copy()
            yaw = math.atan2(pose[1, 0], pose[0, 0])
            position = pose[:3, 3].copy()
            if len(self.keyframes) < self.MAX_KEYFRAMES:
                previous = self.keyframes[-1] if self.keyframes else None
                if previous is None or np.linalg.norm(position[:2]-previous['position'][:2]) > .5 or abs(math.atan2(math.sin(yaw-previous['yaw']), math.cos(yaw-previous['yaw']))) > .5:
                    self.keyframes.append({'position': position, 'yaw': yaw})

    def save(self, name, provenance=None):
        if not isinstance(name, str) or not name.strip() or len(name) > 80 or any(ord(c) < 32 for c in name):
            raise ValueError('地图名称须为1–80个可见字符')
        with self.lock:
            if self.db is None or self.count < 1000 or self.accepted_frames < 3:
                raise ValueError('地图点或有效采集帧不足，尚不能保存')
            if shutil.disk_usage(self.root).free < max(256*1024*1024, self.count*40):
                raise ValueError('可用磁盘空间不足，未保存')
            identity = 'map-'+uuid.uuid4().hex[:16]
            folder = self._folder(identity)
            folder.mkdir()
            temp = folder/'cloud.pcd.tmp'
            try:
                with temp.open('xb') as out:
                    out.write(pcd_header(self.count))
                    cursor = self.db.execute('SELECT x,y,z,i FROM points ORDER BY kx,ky,kz')
                    while True:
                        rows = cursor.fetchmany(8192)
                        if not rows:
                            break
                        out.write(np.asarray(rows, dtype='<f4').tobytes())
                    out.flush(); os.fsync(out.fileno())
                temp.replace(folder/'cloud.pcd')
                stored = np.empty((self.count, 3), np.float32)
                cursor = self.db.execute('SELECT x,y,z FROM points')
                offset = 0
                while offset < self.count:
                    rows = cursor.fetchmany(8192)
                    if not rows:
                        break
                    stored[offset:offset+len(rows)] = np.asarray(rows, np.float32)
                    offset += len(rows)
                descriptors, poses = build_place_descriptors(stored[:offset], self.keyframes)
                np.savez_compressed(folder/'contexts.npz', descriptors=descriptors, poses=poses,
                                    version=np.array([DESCRIPTOR_VERSION], np.int32))
                digest = self._digest(folder/'cloud.pcd')
                metadata = {'schema': 'qdog.map/1', 'id': identity, 'name': name.strip(), 'revision': digest[:16],
                            'frame': 'map', 'source_frame': 'odom', 'origin': 'ground_aligned_mapping_odom',
                            'gravity_aligned': True, 'points': self.count, 'voxel_m': self.voxel,
                            'keyframes': int(len(poses)), 'capture_frames': self.accepted_frames,
                            'descriptor_version': DESCRIPTOR_VERSION,
                            'first_map_from_base_link': self.first_pose.tolist(),
                            'capped': self.capped, 'cloud_sha256': digest,
                            'created_at': datetime.datetime.now(datetime.timezone.utc).isoformat(),
                            'provenance': provenance or {}, 'archived': False}
                self._atomic_json(folder/'metadata.json', metadata)
                return metadata
            except Exception:
                # Incomplete folders without metadata are ignored, never exposed as valid maps.
                raise

    @staticmethod
    def _digest(path):
        digest = hashlib.sha256()
        with path.open('rb') as inp:
            for chunk in iter(lambda: inp.read(1024*1024), b''):
                digest.update(chunk)
        return digest.hexdigest()

    @staticmethod
    def _atomic_json(path, value):
        temp = path.with_suffix('.json.tmp')
        with temp.open('w', encoding='utf-8', newline='\n') as out:
            json.dump(value, out, ensure_ascii=False, indent=2, allow_nan=False)
            out.flush(); os.fsync(out.fileno())
        temp.replace(path)

    def metadata(self, map_id, allow_archived=False):
        folder = self._folder(map_id)
        if (folder/'metadata.json').is_symlink() or (folder/'cloud.pcd').is_symlink():
            raise ValueError('地图文件不能为符号链接')
        try:
            meta = json.loads((folder/'metadata.json').read_text(encoding='utf-8'))
        except (OSError, ValueError):
            raise ValueError('地图不存在或未完成保存')
        if (not isinstance(meta, dict) or meta.get('schema') != 'qdog.map/1' or meta.get('id') != map_id or meta.get('frame') != 'map'
                or type(meta.get('points')) is not int or not 1000 <= meta['points'] <= self.MAX_POINTS
                or not isinstance(meta.get('cloud_sha256'), str) or not re.fullmatch('[0-9a-f]{64}', meta['cloud_sha256'])
                or meta.get('revision') != meta['cloud_sha256'][:16]):
            raise ValueError('地图元数据无效')
        if meta.get('archived') and not allow_archived:
            raise ValueError('地图已经归档')
        return meta

    def list_maps(self):
        result = []
        for folder in sorted(self.root.glob('map-*')):
            try:
                result.append(self.metadata(folder.name))
            except ValueError:
                pass
        return result

    def archive(self, map_id):
        with self.lock:
            meta = self.metadata(map_id)
            meta['archived'] = True
            self._atomic_json(self._folder(map_id)/'metadata.json', meta)
            return meta

    def delete(self, map_id):
        with self.lock:
            folder = self._folder(map_id)
            meta = self.metadata(map_id, allow_archived=True)
            if folder.is_symlink() or any(path.is_symlink() for path in folder.iterdir()):
                raise ValueError('地图文件不能为符号链接')
            shutil.rmtree(folder)
            return meta

    def verify(self, map_id):
        meta = self.metadata(map_id)
        self.cloud(map_id)
        if self._digest(self._folder(map_id)/'cloud.pcd') != meta['cloud_sha256']:
            raise ValueError('地图校验和不符，拒绝使用旧revision')
        return meta

    def ensure_descriptors(self, map_id):
        """Rebuild place descriptors once when a saved map still has the old ones.

        The cloud and its revision stay untouched. Call this before recording the
        file identity used to revoke localization.
        """
        folder = self._folder(map_id)
        path = folder/'contexts.npz'
        if path.is_symlink():
            raise ValueError('地图文件不能为符号链接')
        self.metadata(map_id)
        version, poses = 0, np.zeros((0, 4))
        if path.is_file():
            try:
                with np.load(path, allow_pickle=False) as data:
                    if 'version' in data.files:
                        version = int(np.asarray(data['version']).reshape(-1)[0])
                    if 'poses' in data.files:
                        poses = np.asarray(data['poses'], dtype=float)
            except (OSError, ValueError):
                version = 0
        if version >= DESCRIPTOR_VERSION:
            return
        if poses.ndim != 2 or poses.shape[1] != 4 or not len(poses):
            return
        cloud = np.asarray(self.cloud(map_id))
        keyframes = [{'position': row[:3], 'yaw': float(row[3])} for row in poses]
        descriptors, rebuilt = build_place_descriptors(cloud, keyframes)
        if not len(rebuilt):
            return
        temporary = folder/'contexts.write.npz'
        np.savez_compressed(temporary, descriptors=descriptors, poses=rebuilt,
                            version=np.array([DESCRIPTOR_VERSION], np.int32))
        temporary.replace(path)

    def cloud(self, map_id):
        meta = self.metadata(map_id)
        path = self._folder(map_id)/'cloud.pcd'
        # Strictly our own fixed binary format, with a bounded header.
        with path.open('rb') as inp:
            header = bytearray()
            while len(header) < 4096:
                line = inp.readline(512)
                if not line:
                    raise ValueError('PCD头意外结束')
                header.extend(line)
                if line == b'DATA binary\n':
                    break
            else:
                raise ValueError('无效PCD头')
            offset = inp.tell()
        if bytes(header) != pcd_header(meta['points']) or path.stat().st_size != offset+meta['points']*16:
            raise ValueError('地图文件大小或格式不符')
        return np.memmap(path, dtype='<f4', mode='r', offset=offset, shape=(meta['points'], 4))

    def preview(self, map_id, max_points=4096):
        limit = min(4096, max(1, int(max_points)))
        meta = self.metadata(map_id)
        cloud = self.cloud(map_id)
        xyz = np.asarray(cloud[np.linspace(0, len(cloud)-1, min(limit, len(cloud)), dtype=int), :3])
        return {'map_id': map_id, 'revision': meta['revision'], 'frame': 'map', 'points': xyz.tolist(),
                'xy_bounds': [float(cloud[:, 0].min()), float(cloud[:, 1].min()), float(cloud[:, 0].max()), float(cloud[:, 1].max())]}

    def display_xyz(self, map_id, limit=400000):
        """Every saved point, unless the cloud is above the browser budget."""
        limit = int(limit)
        if limit < 1:
            raise ValueError('显示点数不对')
        cloud = self.cloud(map_id)
        xyz = np.ascontiguousarray(cloud[:, :3], dtype='<f4')
        total = int(xyz.shape[0])
        if total <= limit:
            return xyz, total
        chosen = xyz
        voxel = 0.1
        while len(chosen) > limit and voxel < 8.0:
            voxel *= 1.5
            keys = np.floor(xyz.astype(np.float64) / voxel).astype(np.int64)
            _, index = np.unique(keys, axis=0, return_index=True)
            chosen = xyz[np.sort(index)]
        if len(chosen) > limit:
            chosen = chosen[np.linspace(0, len(chosen) - 1, limit, dtype=int)]
        return np.ascontiguousarray(chosen, dtype='<f4'), total
