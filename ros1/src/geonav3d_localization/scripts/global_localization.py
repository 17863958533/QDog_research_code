#!/usr/bin/env python3
# coding=utf8
"""
GeoNav3D Localization - Global Localization Node
Adapted from FAST_LIO_LOCALIZATION for use with GeoNav3D navigation system.
Uses Open3D ICP (coarse + fine) for scan-to-map matching.

All data sources use async callbacks so that /initialpose clicks are never lost
even if the map hasn't loaded yet.
"""
from __future__ import print_function, division, absolute_import

import copy
import _thread
import time
import sys
import threading

import numpy as np

try:
    import open3d as o3d
except ImportError as e:
    print(f"Failed to import open3d: {e}")
    print("Please install: pip3 install 'open3d>=0.16.0'")
    sys.exit(1)

import rospy
import ros_numpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Pose, Point, Quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
import tf
import tf.transformations

global_map = None
initialized = False
T_map_to_odom = np.eye(4)
cur_odom = None
cur_scan = None
pending_initial_pose = None
init_lock = threading.Lock()
# 由地图尺寸自适应推导的粗配准尺度（cb_map 中计算）。
# 固定用 5 会把小场景地图降采样到 2m 体素（0.4*5），只剩几十个点，
# 粗配准直接破坏用户拖拽的初值 → 精配准掉入错误局部极小值。
coarse_scale = None
# 常驻 TF listener（在 main 中创建）。旧实现每次重定位现场 new 一个
# TransformListener，缓冲区来不及填充，odom->base 查询几乎必然超时回退。
tf_listener = None


def pose_to_mat(pose_msg):
    return np.matmul(
        tf.listener.xyz_to_mat44(pose_msg.pose.pose.position),
        tf.listener.xyzw_to_mat44(pose_msg.pose.pose.orientation),
    )


def msg_to_array(pc_msg):
    pc_array = ros_numpy.numpify(pc_msg)
    pc = np.zeros([len(pc_array), 3])
    pc[:, 0] = pc_array['x']
    pc[:, 1] = pc_array['y']
    pc[:, 2] = pc_array['z']
    return pc


def registration_at_scale(pc_scan, pc_map, initial, scale, point_to_plane=False):
    """按 scale 降采样后做一轮 ICP。

    point_to_plane=True 时用点到面误差（需要目标法线）：在走廊/小房间这类
    以平面墙体为主的退化场景中，点到点 ICP 很容易沿墙"滑动"或停在错误位置，
    点到面约束能显著改善收敛。法线估计失败时自动回退点到点。
    """
    try:
        reg = o3d.pipelines.registration
    except AttributeError:
        reg = o3d.registration

    scan_d = voxel_down_sample(pc_scan, SCAN_VOXEL_SIZE * scale)
    map_d = voxel_down_sample(pc_map, MAP_VOXEL_SIZE * scale)

    estimation = reg.TransformationEstimationPointToPoint()
    if point_to_plane:
        try:
            map_d.estimate_normals(
                search_param=o3d.geometry.KDTreeSearchParamHybrid(
                    radius=MAP_VOXEL_SIZE * scale * 2.5, max_nn=20))
            estimation = reg.TransformationEstimationPointToPlane()
        except Exception as exc:
            rospy.logwarn_throttle(30, 'Normal estimation failed (%s); '
                                       'falling back to point-to-point ICP.' % exc)

    result_icp = reg.registration_icp(
        scan_d, map_d, 1.0 * scale, initial, estimation,
        reg.ICPConvergenceCriteria(max_iteration=20))
    return result_icp.transformation, result_icp.fitness


def inverse_se3(trans):
    trans_inverse = np.eye(4)
    trans_inverse[:3, :3] = trans[:3, :3].T
    trans_inverse[:3, 3] = -np.matmul(trans[:3, :3].T, trans[:3, 3])
    return trans_inverse


def publish_point_cloud(publisher, header, pc):
    data = np.zeros(len(pc), dtype=[
        ('x', np.float32),
        ('y', np.float32),
        ('z', np.float32),
        ('intensity', np.float32),
    ])
    data['x'] = pc[:, 0]
    data['y'] = pc[:, 1]
    data['z'] = pc[:, 2]
    if pc.shape[1] == 4:
        data['intensity'] = pc[:, 3]
    msg = ros_numpy.msgify(PointCloud2, data)
    msg.header = header
    publisher.publish(msg)


def crop_global_map_in_FOV(global_map, pose_estimation, cur_odom):
    # pose_estimation: T_map_to_odom (camera_init); cur_odom: T_odom_to_body (aft_mapped)
    T_odom_to_body = pose_to_mat(cur_odom)
    T_map_to_body = np.matmul(pose_estimation, T_odom_to_body)
    T_body_to_map = inverse_se3(T_map_to_body)

    global_map_in_map = np.array(global_map.points)
    global_map_in_map = np.column_stack([global_map_in_map, np.ones(len(global_map_in_map))])
    global_map_in_body = np.matmul(T_body_to_map, global_map_in_map.T).T

    if FOV > 3.14:
        indices = np.where(
            (global_map_in_body[:, 0] < FOV_FAR) &
            (np.abs(np.arctan2(global_map_in_body[:, 1], global_map_in_body[:, 0])) < FOV / 2.0)
        )
    else:
        indices = np.where(
            (global_map_in_body[:, 0] > 0) &
            (global_map_in_body[:, 0] < FOV_FAR) &
            (np.abs(np.arctan2(global_map_in_body[:, 1], global_map_in_body[:, 0])) < FOV / 2.0)
        )
    global_map_in_FOV = o3d.geometry.PointCloud()
    global_map_in_FOV.points = o3d.utility.Vector3dVector(np.squeeze(global_map_in_map[indices, :3]))

    header = cur_odom.header
    header.frame_id = 'map'
    publish_point_cloud(pub_submap, header, np.array(global_map_in_FOV.points)[::10])

    return global_map_in_FOV


def transform_delta(T_old, T_new):
    """两次 map->odom 估计之间的平移 (m) / 旋转 (rad) 差异。"""
    delta = np.matmul(inverse_se3(T_old), T_new)
    trans = float(np.linalg.norm(delta[:3, 3]))
    cos_angle = (np.trace(delta[:3, :3]) - 1.0) * 0.5
    angle = float(np.arccos(np.clip(cos_angle, -1.0, 1.0)))
    return trans, angle


def global_localization(pose_estimation, user_init=False):
    """Scan-to-map ICP。

    user_init=True 表示由用户拖拽 /initialpose 触发（含追踪期重新拖拽）：
      - 使用较宽松的初始阈值 LOCALIZATION_TH；
      - 不做跳变门控（用户显式指定的位姿允许大幅修正）。
    追踪期的周期性刷新（user_init=False 且已初始化）：
      - 使用更严格的 TRACKING_TH，抑制行人/动态物体造成的错误匹配；
      - 拒绝相对上一估计的平移/旋转跳变，防止定位图标被"带跑"。
    """
    global global_map, cur_scan, cur_odom, T_map_to_odom
    rospy.loginfo('Global localization by scan-to-map matching......')

    if cur_odom is None:
        rospy.logwarn('Odometry not received yet, skipping')
        return False

    scan_tobe_mapped = copy.copy(cur_scan)
    if scan_tobe_mapped is None or len(scan_tobe_mapped.points) == 0:
        rospy.logwarn('Current scan is empty, skipping')
        return False

    try:
        tic = time.time()
        global_map_in_FOV = crop_global_map_in_FOV(global_map, pose_estimation, cur_odom)

        fov_size = len(global_map_in_FOV.points)
        scan_size = len(scan_tobe_mapped.points)
        rospy.loginfo('FOV map points: {}, scan points: {}'.format(fov_size, scan_size))

        if fov_size < 100:
            rospy.logwarn('Too few map points in FOV ({}), initial pose may be far off'.format(fov_size))
            return False

        scale_coarse = coarse_scale if coarse_scale else 5.0
        transformation, fitness_coarse = registration_at_scale(
            scan_tobe_mapped, global_map_in_FOV, initial=pose_estimation, scale=scale_coarse)
        rospy.loginfo('Coarse ICP (scale={:.1f}) fitness: {:.4f}'.format(
            scale_coarse, fitness_coarse))

        transformation, fitness = registration_at_scale(
            scan_tobe_mapped, global_map_in_FOV, initial=transformation, scale=1,
            point_to_plane=USE_POINT_TO_PLANE)

        toc = time.time()
        rospy.loginfo('Fine ICP fitness: {:.4f}, time: {:.3f}s'.format(fitness, toc - tic))

        tracking_update = initialized and not user_init
        threshold = TRACKING_TH if tracking_update else LOCALIZATION_TH

        if fitness <= threshold:
            rospy.logwarn('ICP fitness too low: {:.4f} < threshold {:.4f}'.format(
                fitness, threshold))
            if not tracking_update:
                rospy.logwarn('Try clicking 2D Pose Estimate closer to the real position')
            return False

        # 用户拖拽初值的偏离门控：用户拖出的位置是强先验，ICP 收敛结果如果
        # 落到离拖拽点很远的地方（小场景里粗配准特别容易掉进错误局部极小值，
        # 且 fitness 仍能超过阈值），必须判为失败而不是"成功但位置不对"。
        if user_init or not initialized:
            T_odom_to_body = pose_to_mat(cur_odom)
            pos_result = np.matmul(transformation, T_odom_to_body)[:3, 3]
            pos_expected = np.matmul(pose_estimation, T_odom_to_body)[:3, 3]
            init_dev = float(np.linalg.norm(pos_result[:2] - pos_expected[:2]))
            _, init_rot_dev = transform_delta(pose_estimation, transformation)
            if init_dev > MAX_INIT_CORRECTION_M or \
                    init_rot_dev > np.radians(MAX_INIT_CORRECTION_DEG):
                rospy.logwarn(
                    'Init ICP result REJECTED: converged %.2fm / %.1fdeg away from the '
                    'dragged pose (gate %.2fm / %.1fdeg, fitness=%.3f). This is almost '
                    'certainly a wrong local minimum. Drag the initial pose again, '
                    'closer to the robot and with a more accurate heading.',
                    init_dev, np.degrees(init_rot_dev),
                    MAX_INIT_CORRECTION_M, MAX_INIT_CORRECTION_DEG, fitness)
                return False

        # 追踪期跳变门控：行人等动态物体可能让 ICP 收敛到错误位姿，
        # 其特征是 map->odom 突然大幅跳变。拒绝该次更新，保留上一估计。
        if tracking_update:
            trans_jump, rot_jump = transform_delta(T_map_to_odom, transformation)
            if trans_jump > MAX_TRACKING_JUMP_M or rot_jump > np.radians(MAX_TRACKING_JUMP_DEG):
                rospy.logwarn(
                    'Tracking update REJECTED: jump %.2fm / %.1fdeg exceeds gate '
                    '(%.2fm / %.1fdeg). Likely dynamic-object interference; keep previous pose. '
                    'If the robot really moved, drag a new initial pose.',
                    trans_jump, np.degrees(rot_jump),
                    MAX_TRACKING_JUMP_M, MAX_TRACKING_JUMP_DEG)
                return False

        T_map_to_odom = transformation

        map_to_odom = Odometry()
        xyz = tf.transformations.translation_from_matrix(T_map_to_odom)
        quat = tf.transformations.quaternion_from_matrix(T_map_to_odom)
        map_to_odom.pose.pose = Pose(Point(*xyz), Quaternion(*quat))
        map_to_odom.header.stamp = cur_odom.header.stamp
        map_to_odom.header.frame_id = 'map'
        pub_map_to_odom.publish(map_to_odom)
        rospy.loginfo('Localization SUCCEEDED! fitness={:.4f}'.format(fitness))
        return True
    except Exception as e:
        rospy.logerr('Localization failed with exception: {}'.format(e))
        import traceback
        rospy.logerr(traceback.format_exc())
        return False


def voxel_down_sample(pcd, voxel_size):
    try:
        pcd_down = pcd.voxel_down_sample(voxel_size)
    except AttributeError:
        try:
            pcd_down = o3d.geometry.voxel_down_sample(pcd, voxel_size)
        except:
            rospy.logwarn("voxel_down_sample not available, using original point cloud")
            pcd_down = pcd
    return pcd_down


def cb_map(pc_msg):
    global global_map, coarse_scale
    if global_map is not None:
        return
    global_map = o3d.geometry.PointCloud()
    global_map.points = o3d.utility.Vector3dVector(msg_to_array(pc_msg)[:, :3])
    global_map = voxel_down_sample(global_map, MAP_VOXEL_SIZE)

    # 按地图对角线尺寸自适应粗配准 scale：
    #   大场景（>60m）保持 5.0（原行为）；小场景收紧到 1.5~5.0 之间。
    # 目的：小房间地图在 scale=5 时会被降采样到 0.4*5=2m 体素、只剩几十个点，
    # 粗 ICP 结果完全不可信，是"重定位成功但位置明显不对"的直接根因。
    try:
        pts = np.asarray(global_map.points)
        diag = float(np.linalg.norm(pts.max(axis=0) - pts.min(axis=0)))
    except Exception:
        diag = 0.0
    coarse_scale = float(np.clip(diag / 12.0, 1.5, COARSE_SCALE_MAX))
    rospy.loginfo('Global map received. ({} points after downsample, '
                  'diag={:.1f}m, coarse_scale={:.1f})'.format(
                      len(global_map.points), diag, coarse_scale))


def cb_initial_pose(pose_msg):
    global pending_initial_pose
    with init_lock:
        p = pose_msg.pose.pose.position
        rospy.loginfo('Received initial pose: x={:.2f} y={:.2f} z={:.2f}'.format(
            p.x, p.y, p.z))
        pending_initial_pose = pose_msg


def cb_save_cur_odom(odom_msg):
    global cur_odom
    cur_odom = odom_msg


def initial_pose_to_map_to_odom(pose_msg):
    """RViz /initialpose is on robot_frame; ICP needs T_map_to_odom (camera_init).

    使用常驻 tf_listener（main 中创建，缓冲已预热）。旧实现每次现场创建
    TransformListener，缓冲为空导致 odom->base 查询超时回退，机器人一旦离开
    SLAM 起点，回退结果就带上整段里程计偏移 → 重定位位置系统性偏错。
    """
    T_map_to_robot = pose_to_mat(pose_msg)
    if ROBOT_FRAME == ODOM_FRAME:
        return T_map_to_robot

    try:
        tf_listener.waitForTransform(
            ODOM_FRAME, ROBOT_FRAME, rospy.Time(0), rospy.Duration(2.0))
        trans, rot = tf_listener.lookupTransform(ODOM_FRAME, ROBOT_FRAME, rospy.Time(0))
    except (tf.Exception, tf.ConnectivityException, tf.LookupException) as ex:
        # TF 不可用时退而求其次：用 body 里程计（aft_mapped）近似 odom->robot，
        # 只差一个静态安装偏置（厘米级），远好于直接当作 identity。
        if cur_odom is not None:
            rospy.logwarn(
                'TF %s -> %s unavailable (%s); approximating with body odometry.',
                ODOM_FRAME, ROBOT_FRAME, ex)
            T_odom_to_body = pose_to_mat(cur_odom)
            return np.matmul(T_map_to_robot, inverse_se3(T_odom_to_body))
        rospy.logwarn(
            'TF %s -> %s unavailable (%s); using initial pose as map->%s directly',
            ROBOT_FRAME, ODOM_FRAME, ex, ODOM_FRAME)
        return T_map_to_robot

    T_odom_to_robot = tf.transformations.concatenate_matrices(
        tf.transformations.translation_matrix(trans),
        tf.transformations.quaternion_matrix(rot))
    T_robot_to_odom = inverse_se3(T_odom_to_robot)
    return np.matmul(T_map_to_robot, T_robot_to_odom)


def run_user_initialization(pose_msg):
    """用户拖拽初始化：带航向扫描重试的 ICP。

    小空间 / 走廊场景下，用户拖出的航向若有偏差，单次 ICP 很容易不收敛。
    这里以拖拽航向为中心做 yaw 扫描（0, ±step, ±2·step, ...），围绕拖拽
    位置原地旋转初值逐个尝试，第一个通过 fitness 阈值 + 偏离门控的结果生效。
    位置始终以拖拽点为准（不参与扰动），因此不会引入位置歧义。
    """
    T_init = initial_pose_to_map_to_odom(pose_msg)

    offsets = [0.0]
    k = 1
    while len(offsets) < max(1, INIT_YAW_ATTEMPTS):
        offsets.append(k * INIT_YAW_STEP_DEG)
        if len(offsets) < INIT_YAW_ATTEMPTS:
            offsets.append(-k * INIT_YAW_STEP_DEG)
        k += 1

    if cur_odom is not None:
        T_odom_to_body = pose_to_mat(cur_odom)
    else:
        T_odom_to_body = np.eye(4)

    for off_deg in offsets:
        if abs(off_deg) < 1e-6:
            T_attempt = T_init
        else:
            rospy.loginfo('Retrying ICP with yaw offset %+.0f deg around the dragged pose...',
                          off_deg)
            # 绕「拖拽预测的机器人位置」旋转初值，位置保持不变。
            p = np.matmul(T_init, T_odom_to_body)[:3, 3]
            Rz = tf.transformations.rotation_matrix(np.radians(off_deg), (0.0, 0.0, 1.0))
            M = np.matmul(
                np.matmul(tf.transformations.translation_matrix(p), Rz),
                tf.transformations.translation_matrix(-p))
            T_attempt = np.matmul(M, T_init)
        if global_localization(T_attempt, user_init=True):
            if abs(off_deg) > 1e-6:
                rospy.loginfo('Converged with yaw offset %+.0f deg.', off_deg)
            return True
    return False


def cb_save_cur_scan(pc_msg):
    global cur_scan
    if not pc_msg.header.frame_id:
        pc_msg.header.frame_id = ODOM_FRAME
    pc_msg.header.stamp = rospy.Time().now()
    pub_pc_in_map.publish(pc_msg)

    pc = msg_to_array(pc_msg)
    cur_scan = o3d.geometry.PointCloud()
    cur_scan.points = o3d.utility.Vector3dVector(pc[:, :3])


def thread_localization():
    """初始化成功后的追踪线程。

    - 周期性 scan-to-map 刷新（带 TRACKING_TH + 跳变门控，见 global_localization）。
    - 支持追踪期用户重新拖拽 /initialpose：以新位姿为 ICP 初值重新匹配，
      解决"定位漂了但拖拽无效"的问题。
    """
    global T_map_to_odom, pending_initial_pose
    while not rospy.is_shutdown():
        rospy.sleep(1 / FREQ_LOCALIZATION)
        if global_map is None:
            continue
        with init_lock:
            pose_msg = pending_initial_pose
            pending_initial_pose = None
        if pose_msg is not None:
            rospy.loginfo('User re-localization received while tracking; '
                          're-running ICP from the dragged pose.')
            if not run_user_initialization(pose_msg):
                rospy.logwarn('User re-localization did not converge; '
                              'keeping previous estimate. Drag again closer to the true pose.')
        else:
            global_localization(T_map_to_odom)


if __name__ == '__main__':
    rospy.init_node('geonav3d_localization')
    rospy.loginfo('GeoNav3D Localization Node Inited...')

    MAP_VOXEL_SIZE = rospy.get_param('~map_voxel_size', 0.4)
    SCAN_VOXEL_SIZE = rospy.get_param('~scan_voxel_size', 0.1)
    FREQ_LOCALIZATION = rospy.get_param('~localization_freq', 0.5)
    LOCALIZATION_TH = rospy.get_param('~localization_threshold', 0.3)
    # 追踪期（已初始化后的周期刷新）更严格的 fitness 阈值：
    # 低阈值下行人/动态物体易让 ICP 收敛到错误位姿并"带跑"定位。
    TRACKING_TH = rospy.get_param('~tracking_threshold', 0.5)
    # 追踪期单次更新允许的最大位姿跳变（超过则拒绝该次更新）。
    MAX_TRACKING_JUMP_M = rospy.get_param('~max_tracking_jump_m', 1.0)
    MAX_TRACKING_JUMP_DEG = rospy.get_param('~max_tracking_jump_deg', 30.0)
    # 用户拖拽初值门控：ICP 结果偏离拖拽位姿超过该值判为失败
    #（防止小场景 fitness 达标但收敛到错误局部极小值 → 位置明显不对）。
    MAX_INIT_CORRECTION_M = rospy.get_param('~max_init_correction_m', 2.0)
    MAX_INIT_CORRECTION_DEG = rospy.get_param('~max_init_correction_deg', 45.0)
    # 粗配准 scale 上限（实际值由地图对角线自适应：clip(diag/12, 1.5, 上限)）。
    COARSE_SCALE_MAX = rospy.get_param('~coarse_scale_max', 5.0)
    # 精配准使用点到面 ICP（走廊/小房间等平面主导场景收敛性更好）。
    USE_POINT_TO_PLANE = rospy.get_param('~use_point_to_plane', True)
    # 用户初始化航向扫描：以拖拽航向为中心尝试 0, ±step, ±2·step ... 共 attempts 次。
    INIT_YAW_ATTEMPTS = int(rospy.get_param('~init_yaw_attempts', 5))
    INIT_YAW_STEP_DEG = rospy.get_param('~init_yaw_step_deg', 15.0)
    FOV = rospy.get_param('~fov', 6.28)
    FOV_FAR = rospy.get_param('~fov_far', 30)

    ODOM_FRAME = rospy.get_param('~odom_frame', 'camera_init')
    ROBOT_FRAME = rospy.get_param('~robot_frame', 'base_link')
    BODY_FRAME = rospy.get_param('~body_frame', 'aft_mapped')
    CLOUD_TOPIC = rospy.get_param('~cloud_topic', '/cloud_registered')
    ODOM_TOPIC = rospy.get_param('~odom_topic', '/aft_mapped_to_init')
    MAP_TOPIC = rospy.get_param('~map_topic', '/map')

    # 常驻 TF listener：提前创建让缓冲预热，重定位时 odom->base 查询才可靠。
    tf_listener = tf.TransformListener()

    pub_pc_in_map = rospy.Publisher('/cur_scan_in_map', PointCloud2, queue_size=1)
    pub_submap = rospy.Publisher('/submap', PointCloud2, queue_size=1)
    pub_map_to_odom = rospy.Publisher('/map_to_odom', Odometry, queue_size=1)

    rospy.Subscriber(CLOUD_TOPIC, PointCloud2, cb_save_cur_scan, queue_size=1)
    rospy.Subscriber(ODOM_TOPIC, Odometry, cb_save_cur_odom, queue_size=1)
    rospy.Subscriber(MAP_TOPIC, PointCloud2, cb_map, queue_size=1)
    rospy.Subscriber('/initialpose', PoseWithCovarianceStamped, cb_initial_pose, queue_size=1)

    rospy.loginfo('Subscribed to all topics. Waiting for data...')

    rate = rospy.Rate(2)
    last_status = ''
    while not rospy.is_shutdown() and not initialized:
        status = ''
        if global_map is None:
            status = 'Waiting for map on {} ...'.format(MAP_TOPIC)
        elif pending_initial_pose is None:
            status = 'Map loaded. Click 2D Pose Estimate in RViz!'
        elif cur_scan is None:
            status = 'Waiting for scan data ({})...'.format(CLOUD_TOPIC)
        elif cur_odom is None:
            status = 'Waiting for odometry ({})...'.format(ODOM_TOPIC)

        if status:
            if status != last_status:
                rospy.logwarn(status)
                last_status = status
            rate.sleep()
            continue

        with init_lock:
            pose_msg = pending_initial_pose
            pending_initial_pose = None

        rospy.loginfo('All data ready, running ICP...')
        initialized = run_user_initialization(pose_msg)

        if not initialized:
            rospy.logwarn('Relocalization failed. Click 2D Pose Estimate to try again.')
            last_status = ''

    if initialized:
        rospy.loginfo('==============================================')
        rospy.loginfo('   Initialize successfully!')
        rospy.loginfo('==============================================')
        _thread.start_new_thread(thread_localization, ())

    rospy.spin()
