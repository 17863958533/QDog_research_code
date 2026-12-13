"""ROS adapter for bounded map capture and independently verified localization.

No robot movement publishers. Manual/automatic rotation acquisition share the
same scan/geometry gate; chassis rotation is owned by the explicit C1 interlock.
"""
from collections import deque
from contextlib import nullcontext
import datetime
import json
import hashlib
import math
from pathlib import Path
import shutil
import subprocess
import tempfile
import threading
import time
import numpy as np
from map_store import MapStore, alignment_seed, pose_matrix, wrap_angle, write_pcd

GLOBAL_CLOUD_TOPIC = "/qdog/saved_map_odom"
GLOBAL_CLOUD_STAMP_NSEC = 1
GLOBAL_CLOUD_RESOLUTION = 0.10


def warp_points_to_odom(xyz, transform):
    """Map-frame points into odom with the inverse of T_map_odom."""
    points = np.asarray(xyz, dtype=np.float64)
    if points.ndim != 2 or points.shape[1] < 3:
        raise ValueError("点云形状不对")
    odom_from_map = np.linalg.inv(np.asarray(transform, dtype=np.float64))
    return points[:, :3] @ odom_from_map[:3, :3].T + odom_from_map[:3, 3]


def voxel_downsample(xyz, resolution):
    points = np.asarray(xyz, dtype=np.float64)
    if points.size == 0:
        return np.zeros((0, 3), np.float32)
    points = points[np.isfinite(points).all(axis=1)]
    if len(points) == 0:
        return np.zeros((0, 3), np.float32)
    keys = np.floor(points / float(resolution)).astype(np.int64)
    keys -= keys.min(axis=0)
    span = keys.max(axis=0) + 1
    packed = keys[:, 0] + span[0] * (keys[:, 1] + span[1] * keys[:, 2])
    _, index = np.unique(packed, return_index=True)
    centers = (np.floor(points[index] / float(resolution)) + 0.5) * float(resolution)
    return np.ascontiguousarray(centers, np.float32)


def global_planning_cloud(xyz, transform, resolution=GLOBAL_CLOUD_RESOLUTION):
    """Warp into odom, then one point per global-grid cell. Height limits stay in Fast3D."""
    return voxel_downsample(warp_points_to_odom(xyz, transform), resolution)


def global_cloud_stamp(generation):
    return int(generation), GLOBAL_CLOUD_STAMP_NSEC


def tracking_failure_is_blind(text):
    """A locked pose stays when the live cloud cannot offer a new match.

    Zero inliers, or a cloud with no walls after the floor is removed, means the
    matcher cannot see. It does not mean the previous alignment moved.
    """
    message = str(text or "")
    return ("内点 0" in message or "内点 —" in message or message.startswith("地面以上")
            or message.startswith("几乎只有") or message.startswith("结构太扁") or "点云超出匹配预算" in message)


class SavedMapManager:
    def __init__(self, root):
        import rospy
        import tf2_ros
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import PointCloud2
        from std_msgs.msg import String
        self.rospy, self.tf2 = rospy, tf2_ros
        self.root = Path(root).resolve()
        self.relocalization_work = self.root.parent/'references_code/qdog_relocalization_20261112/runtime'
        self.store = MapStore(self.root/'qdog_data/map_library')
        self.lock = threading.RLock()
        self.capture_enabled = False
        self.keep_capture_on_jump = False
        self.replay_age_limit = 0.75
        self.active = None
        self.active_files = None
        self.operation = None
        self.generation = 0
        self.state = {'state': 'idle', 'mode': None, 'reason': '请选择地图并完成重定位'}
        self.latest_cloud = None
        self.pending_ros_cloud = None
        self.latest_odom = None
        self.last_cloud_at = 0.
        self.samples = deque(maxlen=20)
        self.transform = None
        self.verified_at = 0.
        self.tracking_misses = 0
        self.job_started = 0.
        self.last_check_at = 0.
        self.start_yaw = self.last_yaw = self.sweep_yaw = 0.
        self.yaw_min = self.yaw_max = 0.
        self.initial = None
        self.initial_transform = None
        self.initial_odom = None
        self._capture_process = None
        self._native_capture = False
        self._native_matching_generation = None
        self._native_match_lock = threading.Lock()
        self.start_xy = np.zeros(2)
        self.odom_epoch = 0
        self.session_start_stamp = 0.
        self.capture_origin_from_camera = None
        self.tf = tf2_ros.Buffer(cache_time=rospy.Duration(5))
        self.listener = tf2_ros.TransformListener(self.tf)
        self.broadcaster = tf2_ros.TransformBroadcaster()
        self.status_pub = rospy.Publisher('/qdog/map/localization_status', String, queue_size=1, latch=True)
        self.navigation_pub = rospy.Publisher('/qdog/navigation_cloud', PointCloud2, queue_size=1)
        self.global_lock = None
        self.global_lock_generation = None
        self.global_lock_map = None
        self._global_dirty = False
        self._global_publishing = False
        self.global_pub = rospy.Publisher(GLOBAL_CLOUD_TOPIC, PointCloud2, queue_size=1, latch=True)
        rospy.Subscriber('/qdog/odom', Odometry, self._odom, queue_size=1)
        rospy.Subscriber('/cloud_registered', PointCloud2, self._cloud, queue_size=1, buff_size=8388608)
        rospy.Subscriber('/qdog/relocalization_capture/status', String, self._capture_status, queue_size=1)
        rospy.on_shutdown(self._cancel_native_capture)
        self.timer = rospy.Timer(rospy.Duration(.2), self._publish)
        threading.Thread(target=self._worker, daemon=True).start()

    @staticmethod
    def _pose(position, orientation):
        from tf.transformations import quaternion_matrix
        q = [orientation.x, orientation.y, orientation.z, orientation.w]
        if not np.isfinite(q).all() or abs(np.linalg.norm(q)-1) > .1:
            raise ValueError('invalid quaternion')
        matrix = quaternion_matrix(np.asarray(q)/np.linalg.norm(q))
        matrix[:3, 3] = [position.x, position.y, position.z]
        if not np.isfinite(matrix).all():
            raise ValueError('invalid position')
        return matrix

    def _odom(self, msg):
        if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_link':
            return
        age = (self.rospy.Time.now()-msg.header.stamp).to_sec()
        if not -.05 <= age <= getattr(self, "replay_age_limit", 0.75):
            return
        try:
            pose = self._pose(msg.pose.pose.position, msg.pose.pose.orientation)
        except ValueError:
            return
        with self.lock:
            previous = self.latest_odom
            jumped = previous and (msg.header.stamp.to_sec() < previous[2]-.05 or np.linalg.norm(pose[:3, 3]-previous[0][:3, 3]) > .75)
            if jumped and not getattr(self, "keep_capture_on_jump", False):
                self.odom_epoch += 1
                if self.capture_enabled:
                    self.end_capture()
                self._invalidate('里程计重启、时间回跳或跳变，必须重新重定位')
            elif jumped:
                self.rospy.logwarn_throttle(5, "map capture kept across an odometry jump")
            self.latest_odom = (pose, time.monotonic(), msg.header.stamp.to_sec())

    def _cloud(self, msg):
        if getattr(self, '_native_capture', False) and self.state['state'] in ('collecting', 'settling', 'matching'):
            return
        now = time.monotonic()
        if now-self.last_cloud_at < .8 or len(msg.data) > 8388608 or not msg.width*msg.height:
            return
        if msg.header.frame_id not in ('camera_init', 'odom') or not self.latest_odom:
            return
        age = (self.rospy.Time.now()-msg.header.stamp).to_sec()
        if msg.header.stamp.to_sec() < self.session_start_stamp or not -.05 <= age <= getattr(self, "replay_age_limit", 0.75):
            return
        self.last_cloud_at = now
        with self.lock:
            self.pending_ros_cloud = msg

    def _decode_capture_cloud(self, msg):
        """Parse off the ROS callback. A full scan in that callback was holding up odometry."""
        now = time.monotonic()
        try:
            from sensor_msgs import point_cloud2
            if msg.header.frame_id == 'odom':
                matrix = np.eye(4)
            else:
                transform = self.tf.lookup_transform('odom', msg.header.frame_id, msg.header.stamp, self.rospy.Duration(.08)).transform
                matrix = self._pose(transform.translation, transform.rotation)
            fields = {f.name for f in msg.fields}
            names = ('x', 'y', 'z', 'intensity') if 'intensity' in fields else ('x', 'y', 'z')
            step = max(1, math.ceil(msg.width*msg.height/60000))
            rows = []
            for i, point in enumerate(point_cloud2.read_points(msg, field_names=names, skip_nans=True)):
                if i % step == 0:
                    rows.append(point)
                if i and i % 4000 == 0:
                    time.sleep(0)
                if len(rows) >= 60000:
                    break
            cloud = np.asarray(rows, np.float32).reshape(-1, len(names))
            if len(names) == 3:
                cloud = np.column_stack((cloud, np.zeros(len(cloud), np.float32)))
            cloud[:, :3] = cloud[:, :3] @ matrix[:3, :3].T+matrix[:3, 3]
            with self.lock:
                if self.latest_odom and now-self.latest_odom[1] < .75:
                    self.latest_cloud = (cloud, self.latest_odom[0].copy(), now, self.odom_epoch)
                    if self.capture_enabled and self.capture_origin_from_camera is None:
                        self.capture_origin_from_camera = matrix.copy()
        except (ValueError, self.tf2.TransformException) as exc:
            self.rospy.logwarn_throttle(5, 'Saved map capture waiting for timestamped TF: %s', exc)

    def _invalidate(self, reason):
        self.generation += 1
        self.transform, self.verified_at = None, 0.
        self.tracking_misses = 0
        self._drop_global_lock()
        self.state = dict(self.state, state='failed', reason=reason, finish_requested=False)
        self.samples.clear()
        self._cancel_native_capture()

    def _fresh(self):
        return (self.transform is not None and self.state['state'] == 'verified' and self.latest_odom is not None
                and time.monotonic()-self.latest_odom[1] < .75
                and -.05 <= self.rospy.Time.now().to_sec()-self.latest_odom[2] <= .75 and self._check_immutable())

    def _file_identity(self, map_id):
        result = {}
        for name in ('cloud.pcd', 'contexts.npz', 'metadata.json'):
            path = self.store._folder(map_id)/name
            if path.is_symlink() or not path.is_file():
                raise ValueError('地图文件缺失或路径无效')
            stat = path.stat()
            result[name] = (stat.st_ino, stat.st_size, stat.st_mtime_ns)
        return result

    def _check_immutable(self):
        try:
            if not self.active or self.active_files is None or self._file_identity(self.active['id']) != self.active_files:
                raise ValueError('已加载地图文件发生改变，必须重新加载和验证')
            return True
        except (ValueError, OSError) as exc:
            self._invalidate(str(exc))
            return False

    def status(self):
        with self.lock:
            fresh = bool(self._fresh())
            localization = {'fresh': fresh, 'verified': fresh, 'frame': 'map', 'age_s': round(time.monotonic()-self.verified_at, 3) if self.verified_at else None}
            if self.active:
                localization.update(map_id=self.active['id'], revision=self.active['revision'])
            if fresh:
                localization['T_map_odom'] = self.transform.tolist()
                pose = self.transform @ self.latest_odom[0]
                localization.update(position=pose[:3, 3].tolist(), yaw=math.atan2(pose[1, 0], pose[0, 0]))
            if getattr(self, 'global_lock', None) is not None:
                localization['global_cloud_generation'] = int(self.global_lock_generation)
            return {'saved_map': dict(self.active) if self.active else None,
                    'relocalization': dict(self.state), 'map_localization': localization,
                    'map_capture': {'running': self.capture_enabled, 'points': self.store.count,
                                    'frames': self.store.accepted_frames, 'capped': self.store.capped},
                    'map_operation': dict(self.operation) if self.operation else None}

    def list_maps(self):
        with self.lock:
            return {'maps': self.store.list_maps(), 'active': dict(self.active) if self.active else None}

    def preview(self, map_id, max_points=4096):
        return self.store.preview(map_id, max_points)

    def display_xyz(self, map_id, limit=400000):
        return self.store.display_xyz(map_id, limit)

    def display_xyz_in_odom(self, map_id, limit=400000):
        """Saved map for the page. The frozen global lock wins over a later tracking nudge."""
        xyz, total = self.display_xyz(map_id, limit)
        with self.lock:
            matrix = self._display_matrix()
            if matrix is None:
                return xyz, total, False
        return np.ascontiguousarray(warp_points_to_odom(xyz, matrix), np.float32), total, True

    def _display_matrix(self):
        if getattr(self, 'global_lock', None) is not None:
            return self.global_lock
        if self._fresh() and self.transform is not None:
            return self.transform
        return None

    def _remember_global_lock(self, matrix):
        """Keep the first alignment of this localization. Tracking may update T without moving the grid."""
        if not hasattr(self, 'global_lock'):
            self.global_lock = None
            self.global_lock_generation = None
            self.global_lock_map = None
            self._global_dirty = False
            self._global_publishing = False
        if self.global_lock is not None and self.global_lock_generation == self.generation:
            return
        self.global_lock = np.array(matrix, dtype=float, copy=True)
        self.global_lock_generation = self.generation
        self.global_lock_map = self.active['id'] if self.active else None
        self._global_dirty = True

    def _drop_global_lock(self):
        if not hasattr(self, 'global_lock'):
            self.global_lock = None
            self.global_lock_generation = None
            self.global_lock_map = None
            self._global_dirty = False
            self._global_publishing = False
        if self.global_lock is None:
            return
        self.global_lock = None
        self.global_lock_map = None
        self._global_dirty = True

    def begin_capture(self):
        with self.lock:
            if self.operation and self.operation['state'] == 'running':
                raise ValueError('地图仍在保存，请等待完成再开始新建图')
            self.cancel_localization()
            self.active = None
            self.store.begin()
            self.samples.clear(); self.latest_cloud = None
            self.latest_odom = None
            self.session_start_stamp = self.rospy.Time.now().to_sec()
            self.capture_origin_from_camera = None
            self.capture_enabled = True

    def end_capture(self):
        with self.lock:
            auto_save = self.capture_enabled and self.store.count >= 1000 and self.store.accepted_frames >= 3
            self.capture_enabled = False
            self.keep_capture_on_jump = False
            self.replay_age_limit = 0.75
            self._invalidate('定位进程已停止')
            self.latest_odom = None
            if auto_save and not (self.operation and self.operation['state'] == 'running'):
                stamp = datetime.datetime.now(datetime.timezone(datetime.timedelta(hours=8)))
                self.save('自动保存 '+stamp.strftime('%Y-%m-%d %H:%M:%S'))

    def save(self, name):
        with self.lock:
            if self.operation and self.operation['state'] == 'running':
                raise ValueError('正在保存地图，请等待完成')
            self.operation = {'state': 'running', 'action': 'save', 'name': name}
        def write():
            try:
                calibration = self.root/'qdog_slam/src/qdog_lidar_bridge/config/static_dual_lidar.yaml'
                with self.lock:
                    origin = self.capture_origin_from_camera.tolist() if self.capture_origin_from_camera is not None else None
                meta = self.store.save(name, {'lidar_frame': 'base_link', 'imu': 'upper MID360 qdog_imu',
                                              'extrinsics': 'qdog_lidar_bridge/config/static_dual_lidar.yaml',
                                              'extrinsics_sha256': hashlib.sha256(calibration.read_bytes()).hexdigest(),
                                              'T_odom_camera_init': origin,
                                              'ground_frame': 'odom', 'voxel_accumulator': 'SQLite bounded cache 4MiB'})
                with self.lock:
                    self.operation = {'state': 'completed', 'action': 'save', 'map': meta}
            except Exception as exc:
                with self.lock:
                    self.operation = {'state': 'failed', 'action': 'save', 'reason': str(exc)[:300]}
        threading.Thread(target=write, daemon=True).start()
        return {'accepted': True}

    def load(self, map_id):
        with self.lock:
            if self.capture_enabled:
                raise ValueError('请先保存并停止建图，再切换导航地图')
            self.cancel_localization()
        self.store.ensure_descriptors(map_id)
        before = self._file_identity(map_id)
        meta = self.store.verify(map_id)
        after = self._file_identity(map_id)
        if before != after:
            raise ValueError('地图文件在加载验证期间发生变化')
        with self.lock:
            self.active = {k: meta[k] for k in ('id', 'revision', 'frame', 'name', 'points')}
            self.active_files = after
            self.state = {'state': 'idle', 'mode': None, 'map_id': map_id, 'revision': meta['revision'], 'reason': '地图已选择，尚未重定位'}
            return dict(self.active)

    def archive(self, map_id):
        with self.lock:
            if self.active and self.active['id'] == map_id:
                self.cancel_localization(); self.active = None
            return self.store.archive(map_id)

    def delete(self, map_id):
        with self.lock:
            if self.capture_enabled:
                raise ValueError('正在建图，不能删除地图')
            if self.operation and self.operation.get('state') == 'running':
                raise ValueError('正在保存地图，请等待完成再删除')
            removed = self.store.delete(map_id)
            if self.active and self.active['id'] == map_id:
                self.cancel_localization()
                self.active = None
                self.active_files = None
            return removed

    def start_localization(self, mode, map_id, initial_pose=None, scene=None):
        if mode not in ('manual_scan', 'auto_scan', 'initial_pose'):
            raise ValueError('未知重定位模式')
        if scene not in ('indoor', 'outdoor'):
            raise ValueError('请先选择室内或室外')
        with self.lock:
            if not self.active or self.active['id'] != map_id:
                raise ValueError('请先加载同一张地图')
            if self.capture_enabled or not self.latest_odom or time.monotonic()-self.latest_odom[1] > .75:
                raise ValueError('需要停止建图采集并启动新鲜定位里程计')
            if mode == 'initial_pose':
                if not isinstance(initial_pose, dict) or any(type(initial_pose.get(k)) not in (int, float) or not math.isfinite(initial_pose[k]) for k in ('x', 'y', 'yaw')):
                    raise ValueError('初始位姿必须是map系有限x/y/yaw')
                if abs(initial_pose['yaw']) > math.pi:
                    raise ValueError('初始朝向须为[-pi,pi]弧度')
            self.cancel_localization()
            self.initial = initial_pose
            self.job_started = time.monotonic()
            pose = self.latest_odom[0]
            self.initial_odom = pose.copy()
            self.initial_transform = None
            if mode == 'initial_pose':
                angle = wrap_angle(float(initial_pose['yaw'])-math.atan2(pose[1, 0], pose[0, 0]))
                self.initial_transform = alignment_seed(initial_pose['x'], initial_pose['y'], angle, pose[:3, 3])
            self.start_yaw = self.last_yaw = math.atan2(pose[1, 0], pose[0, 0])
            self.start_xy = np.array(pose[:2, 3], dtype=float, copy=True)
            self.sweep_yaw = self.yaw_min = self.yaw_max = 0.
            quality = {}
            if mode == 'initial_pose':
                quality['initial_pose'] = {'x': float(initial_pose['x']), 'y': float(initial_pose['y']), 'yaw': float(initial_pose['yaw'])}
            reason = ('已提交标定位置，正在采集当前点云' if mode == 'initial_pose'
                      else '请原地转圈。进度满了再点结束采集')
            self.tracking_misses = 0
            self.state = {'state': 'collecting', 'mode': mode, 'scene': scene,
                          'profile': 'manual' if mode == 'initial_pose' else 'scan',
                          'map_id': map_id, 'revision': self.active['revision'],
                          'reason': reason, 'finish_requested': False, 'quality': quality}
            try:
                self._start_native_capture()
            except Exception as exc:
                self._invalidate('C++重定位采集未启动：'+str(exc))
                raise ValueError(self.state['reason']) from exc
            return {'accepted': True}

    def _start_native_capture(self):
        """ROS orchestration only; C++ owns point decoding, selection and freezing."""
        from std_srvs.srv import Trigger
        work = self.relocalization_work
        work.mkdir(parents=True, exist_ok=True)
        job = work/('capture-'+str(time.time_ns()))
        job.mkdir()
        self._native_job = job
        self._native_capture = True
        self._native_matching_generation = None
        executable = self.root/'qdog_slam/devel/lib/qdog_lidar_bridge/relocalization_collector'
        namespace = '/qdog/relocalization_capture'
        for key, value in {'mode': self.state['mode'], 'scene': self.state['scene'],
                           'generation': self.generation, 'output_path': str(job/'live.pcd')}.items():
            self.rospy.set_param(namespace+'/'+key, value)
        with (work/'collector.log').open('w') as output:
            self._capture_process = subprocess.Popen(
                [str(executable), '__name:=relocalization_capture', '__ns:=/qdog'],
                stdin=subprocess.DEVNULL, stdout=output, stderr=subprocess.STDOUT)
        try:
            self.rospy.wait_for_service(namespace+'/start', timeout=5)
            result = self.rospy.ServiceProxy(namespace+'/start', Trigger)()
            if not result.success:
                raise ValueError(result.message)
        except Exception:
            self._cancel_native_capture()
            raise

    def _cancel_native_capture(self):
        process = getattr(self, '_capture_process', None)
        self._capture_process = None
        self._native_capture = False
        if process is not None:
            process.terminate()
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()

    def _capture_status(self, message):
        status = json.loads(message.data)
        with self.lock:
            generation = status['generation']
            if not self._native_capture or generation != self.generation:
                return
            if self.state['state'] not in ('collecting', 'settling', 'matching'):
                return
            quality = dict(self.state.get('quality') or {})
            quality.update({key: value for key, value in status.items()
                            if key not in ('state', 'pose', 'path', 'generation')})
            self.state['quality'] = quality
            native_state = status['state']
            if native_state == 'failed':
                self._invalidate(status.get('reason', '重定位点云采集失败'))
                return
            if native_state == 'settling':
                self.state.update(state='settling', reason='转圈已结束，正在收集静止点云')
            if native_state != 'frozen' or self._native_matching_generation == generation:
                return
            self._native_matching_generation = generation
            self.state.update(state='matching', reason='本次点云已冻结，正在匹配地图')
            pose = np.asarray(status['pose'], dtype=float).reshape(4, 4)
            path = Path(status['path'])
        threading.Thread(target=self._match_frozen_capture, args=(path, pose, generation),
                         name='relocalization-match', daemon=True).start()

    def _match_frozen_capture(self, path, pose, generation):
        with self.lock:
            if generation != self.generation:
                return
            process = self._capture_process
        try:
            with self._native_match_lock:
                self._match(path, pose, False, generation)
        except (ValueError, OSError, subprocess.TimeoutExpired) as exc:
            with self.lock:
                if generation == self.generation:
                    self._invalidate(str(exc))
                    self.rospy.logwarn('Map localization not verified: %s', exc)
        finally:
            with self.lock:
                if self._capture_process is process:
                    self._cancel_native_capture()

    def _collection_ready(self, elapsed, frames, covered):
        """Scan jobs wait for the operator to press finish. A clicked pose does not."""
        if elapsed < 3 or frames < 3:
            return False
        if self.state.get('mode') == 'initial_pose':
            return True
        return covered >= math.radians(270) and bool(self.state.get('finish_requested'))

    def request_finish(self):
        """Operator says the spin is done. Matching starts on the next cloud once the turn is enough."""
        with self.lock:
            mode = self.state.get('mode')
            if self.state.get('finish_requested'):
                return {'accepted': True, 'already': True}
            if self.state.get('state') != 'collecting' or mode not in ('manual_scan', 'auto_scan'):
                raise ValueError('现在没有正在采集的绕圈重定位')
            quality = self.state.get('quality') or {}
            frames = int(quality.get('frames') or 0)
            elapsed = float(quality.get('elapsed_s') or 0)
            covered = float(quality.get('yaw_coverage_deg') or 0)
            missing = []
            if elapsed < 3:
                missing.append('再采集 %.0f 秒' % math.ceil(3-elapsed))
            if frames < 3:
                missing.append('至少还要 %d 帧点云' % (3-frames))
            if covered < 270:
                missing.append('还要再转约 %d°' % int(math.ceil(270-covered)))
            if missing:
                raise ValueError('采集还不够，请继续转圈：'+'，'.join(missing))
            if getattr(self, '_native_capture', False):
                from std_srvs.srv import Trigger
                try:
                    result = self.rospy.ServiceProxy('/qdog/relocalization_capture/finish', Trigger)()
                except self.rospy.ServiceException as exc:
                    raise ValueError('结束采集失败：'+str(exc)) from exc
                if not result.success:
                    raise ValueError(result.message)
            self.state['finish_requested'] = True
            self.state['reason'] = '采集已结束，正在冻结本次点云'
            return {'accepted': True, 'already': False}

    def release_loaded(self):
        """Drop the in-memory map from the page. The file stays on disk."""
        self.cancel_localization()
        with self.lock:
            self.active = None
            self.active_files = None
            self._drop_global_lock()
            self._kick_global_cloud()

    def cancel_localization(self):
        with self.lock:
            self.generation += 1
            self.transform, self.verified_at = None, 0.
            self.tracking_misses = 0
            self.retry_after = 0.
            self.last_check_at = 0.
            self.samples.clear()
            self._drop_global_lock()
            self.state = dict(self.state, state='idle', reason='重定位已取消，导航未就绪', finish_requested=False)
            self._cancel_native_capture()

    def fail_localization(self, reason, generation):
        with self.lock:
            if generation != self.generation:
                return
            self._invalidate(reason)
            self._cancel_native_capture()

    def map_matrix(self):
        """Locked map-from-odom, or None while localization is not usable."""
        with self.lock:
            if not self._fresh():
                return None
            return self.transform.copy()

    def into_map_points(self, xyz):
        matrix = self.map_matrix()
        if matrix is None:
            return None
        points = np.asarray(xyz, dtype=np.float64)
        if points.ndim != 2 or points.shape[1] < 3 or not len(points):
            return None
        return np.asarray(points[:, :3] @ matrix[:3, :3].T + matrix[:3, 3], dtype=np.float32)

    def into_map_pose(self, x, y, z, qx, qy, qz, qw):
        matrix = self.map_matrix()
        if matrix is None:
            return None
        point = matrix @ np.array([x, y, z, 1.], dtype=np.float64)
        from tf.transformations import quaternion_from_matrix, quaternion_multiply
        rotation = quaternion_multiply(quaternion_from_matrix(matrix), [qx, qy, qz, qw])
        return (float(point[0]), float(point[1]), float(point[2]),
                float(rotation[0]), float(rotation[1]), float(rotation[2]), float(rotation[3]))

    def odom_pose_to_map(self, x, y, z=0., yaw=0.):
        """A click on the blue cloud after it has been drawn in odom."""
        with self.lock:
            matrix = self._display_matrix()
            if matrix is None:
                raise ValueError('地图重定位未验证或已过期')
            pose = matrix @ pose_matrix(x, y, z, yaw)
            return {'x': float(pose[0, 3]), 'y': float(pose[1, 3]), 'z': float(pose[2, 3]),
                    'yaw': math.atan2(pose[1, 0], pose[0, 0])}

    def map_to_odom(self, x, y, z=0., yaw=0.):
        with self.lock:
            if not self._fresh():
                raise ValueError('地图重定位未验证或已过期')
            pose = np.linalg.inv(self.transform) @ pose_matrix(x, y, z, yaw)
            return {'x': float(pose[0, 3]), 'y': float(pose[1, 3]), 'z': float(pose[2, 3]), 'yaw': math.atan2(pose[1, 0], pose[0, 0])}

    def _seeds(self, pose, tracking):
        if tracking:
            # The seed is map-from-odom, not the robot's current map pose.
            transform = self.transform
            return [{'pose': [float(transform[0, 3]), float(transform[1, 3]), float(transform[2, 3]),
                              math.atan2(float(transform[1, 0]), float(transform[0, 0]))],
                     'source': 'tracking'}]
        if self.state.get('mode') == 'initial_pose' and self.initial:
            if getattr(self, 'initial_transform', None) is not None:
                return [{'pose': list(self.initial_transform), 'source': 'manual_initial'}]
            yaw = wrap_angle(float(self.initial['yaw'])-math.atan2(pose[1, 0], pose[0, 0]))
            return [{'pose': alignment_seed(self.initial['x'], self.initial['y'], yaw, pose[:3, 3]),
                     'source': 'manual_initial'}]
        return []

    def _write_context_bank(self, map_folder, output):
        path = map_folder/'contexts.npz'
        if path.stat().st_size > 10*1024*1024:
            raise ValueError('描述子库过大')
        with np.load(path, allow_pickle=False) as data:
            descriptors, poses = data['descriptors'], data['poses']
            if (poses.ndim != 2 or poses.shape[1] != 4 or len(poses) > self.store.MAX_KEYFRAMES
                    or descriptors.shape != (len(poses), 20, 60)):
                raise ValueError('描述子库格式错误')
        # One little-endian float32 row per keyframe: map x/y and the v2 20x60 descriptor.
        bank = np.empty((len(poses), 1202), dtype='<f4')
        bank[:, :2] = poses[:, :2]
        bank[:, 2:] = descriptors.reshape(len(poses), 1200)
        bank.tofile(output)

    def _match(self, cloud, pose, tracking, generation):
        with self.lock:
            if generation != self.generation:
                return
            seeds = self._seeds(pose, tracking)
            map_folder = self.store._folder(self.active['id'])
            file_mode = 'tracking' if tracking else self.state.get('mode')
            scene = self.state.get('scene')
            profile = self.state.get('profile')
        if file_mode not in ('initial_pose', 'tracking'):
            file_mode = 'scan'
        if scene not in ('indoor', 'outdoor') or profile not in ('manual', 'scan'):
            raise ValueError('请先选择室内或室外')
        if file_mode != 'scan' and not seeds:
            raise ValueError('没有重定位初始位姿')
        executable = self.root/'qdog_slam/devel/lib/qdog_lidar_bridge/scqn_relocalize'
        if not executable.is_file():
            raise ValueError('重定位几何验证程序尚未编译')
        work = getattr(self, 'relocalization_work', self.root/'qdog_data/localization_jobs')
        work.mkdir(exist_ok=True)
        native_input = isinstance(cloud, Path)
        context = nullcontext(cloud.parent) if native_input else tempfile.TemporaryDirectory(prefix='match-', dir=work)
        with context as folder:
            folder = Path(folder)
            if not native_input:
                write_pcd(folder/'live.pcd', cloud)
            context_bank = folder/'contexts.bin' if file_mode == 'scan' else None
            with (folder/'seeds.txt').open('w') as seed_file:
                seed_file.write('mode %s\nscene %s\nprofile %s\n' % (file_mode, scene, profile))
                if file_mode != 'tracking':
                    reference = getattr(self, 'initial_odom', None) if file_mode == 'initial_pose' else None
                    reference = pose if reference is None else reference
                    seed_file.write('origin %.9f %.9f\n' % (reference[0, 3], reference[1, 3]))
                config = self.root/'qdog_slam/src/qdog_lidar_bridge/config/relocalization.yaml'
                if config.is_file():
                    seed_file.write('config %s\n' % config)
                for seed in seeds:
                    seed_file.write(' '.join('%.9f' % value for value in seed['pose'])+' '+seed['source']+'\n')
            if native_input:
                (folder/'capture.json').write_text(json.dumps({
                    'map_id': self.active['id'], 'map_revision': self.active['revision'],
                    'map_path': str(map_folder/'cloud.pcd'), 'generation': generation,
                    'mode': file_mode, 'scene': scene, 'initial_pose': self.initial,
                    'reference_odom': reference.tolist(), 'snapshot_odom': pose.tolist(),
                    'capture_quality': self.state.get('quality', {})}, ensure_ascii=False, indent=2))
            result_path = folder/'result.json'
            args = [str(executable), str(folder/'live.pcd'), str(map_folder/'cloud.pcd'),
                    str(folder/'seeds.txt'), str(result_path)]
            if context_bank is not None:
                self._write_context_bank(map_folder, context_bank)
                args.append(str(context_bank))
            with self.lock:
                if generation != self.generation:
                    return
            run = subprocess.run(args, stdin=subprocess.DEVNULL,
                                 stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, timeout=12,
                                 env={**__import__('os').environ, 'OMP_NUM_THREADS': '2'})
            if run.returncode:
                detail = run.stderr.decode('utf-8', 'replace')[-180:].strip()
                raise ValueError('几何匹配程序失败' + (('：'+detail) if detail else ''))
            if not result_path.is_file():
                raise ValueError('几何匹配没有返回结果')
            result_text = result_path.read_text()
            result = json.loads(result_text)
        with self.lock:
            if generation != self.generation:
                return
            (work/'last_result.json').write_text(result_text)
        if not result.get('accepted'):
            reason = result.get('reason', 'geometry_not_verified')
            diagnostics = result.get('diagnostics')
            with self.lock:
                if generation == self.generation:
                    quality = dict(self.state.get('quality') or {})
                    if isinstance(diagnostics, dict):
                        quality['geometry_diagnostics'] = diagnostics
                    quality['candidate_sources'] = result.get('candidate_sources', {})
                    quality['candidate_source_attempts'] = result.get('candidate_source_attempts', {})
                    self.state['quality'] = quality
            messages = {
                'geometry_not_verified': '地图与当前点云未通过几何验证；检查地图覆盖、场景变化和初始位置',
                'ambiguous_geometry': '有两个位置都像当前场景，请点选其中一个',
                'insufficient_nonfloor_structure': '地面以上的结构点太少',
                'insufficient_vertical_structure': '几乎只有一片平面，请换到有墙或树木的位置再试',
                'degenerate_scene': '结构太扁，无法确定位置',
                'scene_required': '请先选择室内或室外',
                'registration_budget_exceeded': '匹配超时，请重试或改用点选',
                'input_invalid_or_over_budget': '点云超出匹配预算',
                'no_scan_context_candidate': 'Scan Context没有可靠候选，请补充视角或手动点选初始位置',
                'descriptor_bank_invalid': '地图描述子库格式错误',
                'registration_config_invalid': '重定位参数配置无效',
                'registration_error_or_timeout': '重定位计算失败，详情已保存在本次记录中',
            }
            detail = ''
            if isinstance(diagnostics, dict):
                if 'best_fine_overlap' in diagnostics:
                    coarse = diagnostics.get('best_coarse_overlap')
                    fine = diagnostics.get('best_fine_overlap')
                    rms = diagnostics.get('best_fine_rms_m')
                    items = ['粗匹配 '+('未得到结果' if coarse is None else '%.0f%%' % (100*coarse)),
                             '精匹配 '+('未得到结果' if fine is None else '%.0f%%' % (100*fine))]
                    if rms is not None:
                        items.append('RMS %.3f m' % rms)
                    stage = diagnostics.get('failure_stage', 'geometry')
                    stages = {'configuration': '参数读取', 'live_cloud': '实时点云读取',
                              'live_structure': '实时结构筛选', 'live_voxels': '点云降采样',
                              'scan_context': '地点检索', 'seed': '初始位姿', 'map_cloud': '地图读取',
                              'map_crop': '局部地图裁剪', 'coarse': '粗配准', 'coarse_screen': '粗候选筛选',
                              'refine_crop': '精配准地图裁剪', 'fine': '精配准', 'verification': '几何核验',
                              'ambiguity': '相似位置判定', 'budget': '匹配耗时', 'internal': '配准计算',
                              'geometry': '几何匹配'}
                    items.append('停止于'+stages.get(stage, '几何匹配'))
                    detail = '（'+'，'.join(items)+'）'
                else:
                    overlap = diagnostics.get('best_overlap')
                    rms = diagnostics.get('best_rms_m')
                    hits = diagnostics.get('best_hits')
                    detail = '（重叠 %s，RMS %s，内点 %s）' % (
                        '未计算' if overlap is None else '%.0f%%' % (100*overlap),
                        '未计算' if rms is None else '%.3f m' % rms, hits if hits is not None else '—')
            raise ValueError(messages.get(reason, reason)+detail)
        matrix = np.asarray(result['transform'], dtype=float).reshape(4, 4)
        if not np.isfinite(matrix).all() or not np.allclose(matrix[3], [0, 0, 0, 1], atol=1e-5):
            raise ValueError('无效的配准矩阵')
        with self.lock:
            if generation != self.generation:
                return
            if tracking and self.transform is not None:
                delta = np.linalg.inv(self.transform) @ matrix
                if np.linalg.norm(delta[:3, 3]) > .30 or abs(math.atan2(delta[1, 0], delta[0, 0])) > .12:
                    raise ValueError('持续定位修正过大')
            self.tracking_misses = 0
            self._remember_global_lock(matrix)
            self.transform = matrix
            self.verified_at = time.monotonic()
            hint = (self.state.get('quality') or {}).get('initial_pose')
            quality = {k:v for k,v in result.items() if k not in ('transform',)}
            if hint:
                quality['initial_pose'] = hint
            quality['initial_candidate_source'] = ((self.state.get('quality') or {}).get('initial_candidate_source', 'unlabelled')
                                                   if tracking else result.get('candidate_source', 'unlabelled'))
            self.state = dict(self.state, state='verified', reason='候选已通过独立几何验证',
                              finish_requested=False, quality=quality)

    def _worker(self):
        last_processed = 0.
        while not self.rospy.is_shutdown():
            time.sleep(.1)
            with self.lock:
                process = getattr(self, '_capture_process', None)
                if self._native_capture and process is not None and process.poll() is not None:
                    self._invalidate('C++重定位采集进程已退出，请重新采集')
                pending = self.pending_ros_cloud
                self.pending_ros_cloud = None
            if pending is not None:
                self._decode_capture_cloud(pending)
            with self.lock:
                latest = self.latest_cloud
                if latest is None or latest[2] <= last_processed:
                    continue
                last_processed = latest[2]
                cloud, pose, observed, epoch = latest
                capture = self.capture_enabled
                state = self.state['state']
                generation = self.generation
                if epoch != self.odom_epoch:
                    continue
            try:
                if capture:
                    with self.lock:
                        if generation != self.generation or not self.capture_enabled:
                            continue
                        self.store.ingest(cloud, pose)
                if state not in ('collecting', 'verified'):
                    continue
                if state == 'collecting' and getattr(self, '_native_capture', False):
                    continue
                with self.lock:
                    if generation != self.generation:
                        continue
                    self.samples.append(cloud[::max(1, math.ceil(len(cloud)/3000))].copy())
                    yaw = math.atan2(pose[1, 0], pose[0, 0])
                    self.sweep_yaw += math.atan2(math.sin(yaw-self.last_yaw), math.cos(yaw-self.last_yaw))
                    self.last_yaw = yaw
                    self.yaw_min, self.yaw_max = min(self.yaw_min, self.sweep_yaw), max(self.yaw_max, self.sweep_yaw)
                    elapsed = time.monotonic()-self.job_started
                    returned = abs(math.atan2(math.sin(yaw-self.start_yaw), math.cos(yaw-self.start_yaw))) < math.radians(25)
                    covered = self.yaw_max-self.yaw_min
                    moved = float(np.linalg.norm(pose[:2, 3]-self.start_xy))
                    if state == 'collecting':
                        hint = (self.state.get('quality') or {}).get('initial_pose')
                        self.state['quality'] = {'frames': len(self.samples), 'elapsed_s': round(elapsed, 1),
                                                 'yaw_coverage_deg': round(math.degrees(covered), 1), 'yaw_target_deg': 270,
                                                 'returned_heading': bool(returned), 'translation_m': round(moved, 2)}
                        if hint:
                            self.state['quality']['initial_pose'] = hint
                        if moved > 1. and self.state.get('mode') != 'initial_pose':
                            raise ValueError('请原地转圈，平面位移已超过1米')
                        if elapsed > 120:
                            if self.state.get('mode') != 'initial_pose' and not self.state.get('finish_requested'):
                                raise ValueError('采集超过两分钟，还没有点结束采集')
                            raise ValueError('重定位超过两分钟仍未完成')
                        scan = self.state.get('mode') != 'initial_pose'
                        self.state['quality']['finish_ready'] = bool(
                            elapsed >= 3 and len(self.samples) >= 3 and (not scan or covered >= math.radians(270)))
                        if getattr(self, 'retry_after', 0) > time.monotonic():
                            continue
                        # Points are already in odom, so the spin can stop facing any heading.
                        # A scan still waits for the operator's end button.
                        if not self._collection_ready(elapsed, len(self.samples), covered):
                            continue
                        self.state['state'] = 'matching'
                        if scan:
                            self.state['reason'] = '采集已结束，正在匹配地图'
                    elif time.monotonic()-self.last_check_at < 2:
                        continue
                    self.last_check_at = time.monotonic()
                    source = np.concatenate(list(self.samples))[:60000]
                self._match(source, pose, state == 'verified', generation)
            except Exception as exc:
                text = str(exc)[:300]
                with self.lock:
                    if generation != self.generation:
                        continue
                    if self.state.get('state') == 'verified' and self.transform is not None:
                        if tracking_failure_is_blind(text):
                            self.rospy.logwarn_throttle(
                                5, 'Map localization keeping locked pose; live cloud has no new match: %s', text)
                            continue
                        self._note_tracking_miss(text)
                        continue
                    hard = text.startswith('请原地转圈') or '里程计' in text or '几何匹配程序失败' in text
                    if (not hard and self.state.get('mode') in ('manual_scan', 'auto_scan', 'initial_pose')
                            and time.monotonic()-self.job_started < 90):
                        self.retry_after = time.monotonic()+3.
                        self.state['state'] = 'collecting'
                        self.state['reason'] = text
                        self.rospy.logwarn_throttle(3, 'Map localization retrying: %s', text)
                        continue
                    self._invalidate(text)
                self.rospy.logwarn_throttle(3, 'Map localization not verified: %s', text)

    def _note_tracking_miss(self, text):
        """Keep a locked map-from-odom pose. Three rejected updates drop it."""
        self.tracking_misses = getattr(self, 'tracking_misses', 0)+1
        if self.tracking_misses >= 3:
            self._invalidate('定位已偏离，请重新重定位')
            return
        self.rospy.logwarn_throttle(3, 'Map localization keeping locked pose (%d/3): %s', self.tracking_misses, text)

    def _kick_global_cloud(self):
        if not hasattr(self, 'global_pub'):
            return
        with self.lock:
            if not self._global_dirty or self._global_publishing:
                return
            self._global_publishing = True
            self._global_dirty = False
            lock = None if self.global_lock is None else self.global_lock.copy()
            generation = int(self.generation)
            map_id = self.global_lock_map
        threading.Thread(target=self._global_cloud_job, args=(lock, generation, map_id),
                         name='global-cloud', daemon=True).start()

    def _global_cloud_job(self, lock, generation, map_id):
        try:
            if lock is None or not map_id:
                points = np.zeros((0, 3), np.float32)
            else:
                saved = np.asarray(self.store.cloud(map_id))
                points = global_planning_cloud(saved[:, :3], lock)
        except (OSError, ValueError) as exc:
            self.rospy.logwarn('全局点云没有发出：%s', exc)
            with self.lock:
                self._global_dirty = True
            return
        finally:
            with self.lock:
                self._global_publishing = False
        self._emit_global_cloud(points, generation, lock is not None)

    def _emit_global_cloud(self, points, generation, require_lock):
        from sensor_msgs import point_cloud2
        from std_msgs.msg import Header
        header = Header()
        sec, nsec = global_cloud_stamp(generation)
        header.stamp = self.rospy.Time(sec, nsec)
        header.frame_id = 'odom'
        cloud = np.asarray(points, np.float32).reshape(-1, 3)
        message = point_cloud2.create_cloud_xyz32(header, cloud.tolist())
        with self.lock:
            if generation != self.generation:
                return
            if require_lock and self.global_lock is None:
                return
            self.global_pub.publish(message)
            self.rospy.loginfo('全局规划点云 generation %d：%d 点', generation, len(cloud))

    def _publish(self, event):
        self._kick_global_cloud()
        from geometry_msgs.msg import TransformStamped
        from sensor_msgs import point_cloud2
        from std_msgs.msg import Header, String
        from tf.transformations import quaternion_from_matrix
        status = self.status()
        self.status_pub.publish(String(data=json.dumps(status['map_localization'], allow_nan=False)))
        if not status['map_localization']['fresh']:
            if getattr(self, '_navigation_valid', False):
                self._navigation_valid = False
                self.navigation_pub.publish(point_cloud2.create_cloud_xyz32(Header(stamp=self.rospy.Time.now(), frame_id='odom'), []))
            return
        with self.lock:
            matrix, active = self.transform.copy(), dict(self.active)
            base = self.latest_odom[0].copy()
            latest = self.latest_cloud
            generation = self.generation
        msg = TransformStamped();msg.header.stamp = self.rospy.Time.now();msg.header.frame_id = 'map';msg.child_frame_id = 'odom'
        p, q = matrix[:3, 3], quaternion_from_matrix(matrix)
        msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = map(float, p)
        msg.transform.rotation.x, msg.transform.rotation.y, msg.transform.rotation.z, msg.transform.rotation.w = map(float, q)
        with self.lock:
            if generation != self.generation or not self._fresh():
                return
            self.broadcaster.sendTransform(msg)
        # Do not deserialize or publish the entire global map at 5 Hz.
        if not hasattr(self, '_navigation_at') or time.monotonic()-self._navigation_at >= 1.:
            self._navigation_at = time.monotonic()
            try:
                saved = self.store.cloud(active['id'])
                map_base = matrix@base
                selected = np.asarray(saved[(np.abs(saved[:, 0]-map_base[0, 3]) < 12) & (np.abs(saved[:, 1]-map_base[1, 3]) < 12), :3])
                if len(selected) > 45000:
                    selected = selected[np.linspace(0, len(selected)-1, 45000, dtype=int)]
                odom = np.linalg.inv(matrix)
                selected = selected @ odom[:3, :3].T+odom[:3, 3]
                if latest and time.monotonic()-latest[2] < 1.5:
                    selected = np.vstack((selected, latest[0][::max(1, math.ceil(len(latest[0])/15000)), :3]))
                header = Header(stamp=self.rospy.Time.now(), frame_id='odom')
                message = point_cloud2.create_cloud_xyz32(header, selected[:60000].tolist())
                with self.lock:
                    if generation != self.generation or not self._fresh():
                        return
                    self.navigation_pub.publish(message)
                    self._navigation_valid = True
            except (OSError, ValueError) as exc:
                with self.lock:
                    self._invalidate('已选地图文件不可用：'+str(exc))
