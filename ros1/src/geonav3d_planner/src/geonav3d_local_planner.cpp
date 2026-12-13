// =============================================================================
// GeoNav3D - Local planner
// -----------------------------------------------------------------------------
// 在线维护 2.5D 局部高程图 (rolling window) + 在全局 A* 路径上截取局部目标 +
// 用 B 样条曲线对一组离散控制点进行多目标代价优化（平滑 + 避障 + 地形贴合
// + 曲率约束），得到一条更光滑、贴地、躲开新出现障碍的局部参考路径。
//
// 关键设计：
//   1) 高程图：等分辨率正方形栅格（默认 0.1 m，10 m x 10 m）。
//      每个 cell 记录 (mean_height, height_variance, height_max-min, count)。
//      使用「环形缓冲」按机器人位置滑动，避免每次重新分配内存或全量拷贝。
//   2) 障碍判定：variance > σ_obs^2 或 (h_max - h_min) > Δh_obs。
//   3) 距离场：每个 plan 周期对障碍 mask 做一次 2-pass 距离变换，
//      得到「最近障碍距离」(单位米)，用于避障代价的连续梯度。
//   4) 局部目标：沿全局 A* 路径取「前瞻弧长 = lookahead_distance」的点。
//      若 lookahead 段在 2.5D 地图里被障碍封死，回退到最远可达点。
//   5) B 样条：均匀立方 B 样条，control points 数量可配。0,1 锚定机器人当前位
//      姿延伸出来的前两点（保持初始航向），N-1 锚定 local target，其余可优化。
//   6) 优化器：带动量的梯度下降；优化变量为 (x_i, y_i)，z_i 在每步后被
//      硬约束到高程图查询到的地表高度（贴地）。
//
// 线程模型：
//   - cloud / global_path / timer 在单个 ROS 回调线程中执行，避免状态竞争。
//   - 每周期有计算预算，控制器在独立进程检查心跳与点云新鲜度。
//
// 所有可调参数都通过 ROS param 暴露（参考 nav_params.yaml）。
// =============================================================================

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <sstream>
#include <geonav3d_planner/safety_core.hpp>
#include <geonav3d_planner/cloud_contract.hpp>

#include <Eigen/Dense>

#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/ColorRGBA.h>
#include <std_msgs/String.h>
#include <std_srvs/Trigger.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/Marker.h>

namespace
{

// 把一个有符号坐标对正取模到 [0, N) ，用于环形缓冲索引。
inline int wrapMod(int v, int n)
{
  int r = v % n;
  if (r < 0) r += n;
  return r;
}

inline double clampd(double v, double lo, double hi)
{
  return std::max(lo, std::min(hi, v));
}

inline double normalizeAngle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

}  // namespace

class GeoNav3DLocalPlanner
{
public:
  GeoNav3DLocalPlanner()
  : pnh_("~"),
    tf_buffer_(),
    tf_listener_(tf_buffer_),
    cells_(0),
    obstacle_mask_(0),
    dist_to_obstacle_(0)
  {
    loadParams();
    allocMap();

    ros::NodeHandle gnh;
    cloud_sub_ = gnh.subscribe(local_cloud_topic_, 1,
      &GeoNav3DLocalPlanner::onCloud, this);
    global_path_sub_ = gnh.subscribe(global_path_topic_, 1,
      &GeoNav3DLocalPlanner::onGlobalPath, this);
    // 订阅控制器导航状态：仅在「正在导航」时才发布红色障碍栅格；导航终止/到达/空闲
    // 后主动清空，避免 latched 的局部障碍 marker 在停止导航并刷新网页后仍残留。
    nav_status_sub_ = gnh.subscribe(nav_status_topic_, 5,
      &GeoNav3DLocalPlanner::onNavStatus, this);

    local_path_pub_ = gnh.advertise<nav_msgs::Path>(local_path_topic_, 1, true);
    elevation_marker_pub_ = gnh.advertise<visualization_msgs::Marker>(
      elevation_marker_topic_, 1, true);
    obstacle_marker_pub_ = gnh.advertise<visualization_msgs::Marker>(
      obstacle_marker_topic_, 1, true);
    ctrl_points_marker_pub_ = gnh.advertise<visualization_msgs::Marker>(
      ctrl_points_marker_topic_, 1, true);
    target_marker_pub_ = gnh.advertise<visualization_msgs::Marker>(
      target_marker_topic_, 1, true);
    status_pub_ = gnh.advertise<std_msgs::String>(
      planner_status_topic_, 1, true);
    diagnostics_pub_ = gnh.advertise<std_msgs::String>("/local_planner/diagnostics",1,true);
    reload_params_srv_ = pnh_.advertiseService(
      "reload_params", &GeoNav3DLocalPlanner::handleReloadParams, this);

    const double freq = std::max(1.0, plan_frequency_);
    plan_timer_ = gnh.createTimer(
      ros::Duration(1.0 / freq), &GeoNav3DLocalPlanner::onPlanTimer, this);

    if (publish_elevation_marker_ || publish_obstacle_marker_) {
      const double mfreq = std::max(0.5, elevation_publish_frequency_);
      elev_publish_timer_ = gnh.createTimer(
        ros::Duration(1.0 / mfreq), &GeoNav3DLocalPlanner::onPublishMapTimer, this);
    }

    ROS_INFO("[local_planner] online. cloud=%s global_path=%s local_path=%s "
             "working_frame=%s grid=%dx%d res=%.2fm lookahead=%.2fm n_ctrl=%d",
             local_cloud_topic_.c_str(), global_path_topic_.c_str(),
             local_path_topic_.c_str(), working_frame_.c_str(),
             n_cells_, n_cells_, cell_resolution_, lookahead_distance_,
             n_control_points_);
  }

private:
  struct GlobalPathWindow;

  void rebuildBaseFrameCandidates()
  {
    base_frame_candidates_.clear();
    if (!base_frame_.empty()) {
      base_frame_candidates_.push_back(base_frame_);
    }
    for (const char c : base_frame_candidates_csv_) {
      if (c == ',') {
        const auto first = pending_frame_token_.find_first_not_of(" \t");
        const auto last = pending_frame_token_.find_last_not_of(" \t");
        if (first != std::string::npos) {
          const std::string trimmed = pending_frame_token_.substr(first, last - first + 1);
          if (!trimmed.empty() && std::find(base_frame_candidates_.begin(),
              base_frame_candidates_.end(), trimmed) == base_frame_candidates_.end()) {
            base_frame_candidates_.push_back(trimmed);
          }
        }
        pending_frame_token_.clear();
      } else {
        pending_frame_token_.push_back(c);
      }
    }
    const auto first = pending_frame_token_.find_first_not_of(" \t");
    const auto last = pending_frame_token_.find_last_not_of(" \t");
    if (first != std::string::npos) {
      const std::string trimmed = pending_frame_token_.substr(first, last - first + 1);
      if (!trimmed.empty() && std::find(base_frame_candidates_.begin(),
          base_frame_candidates_.end(), trimmed) == base_frame_candidates_.end()) {
        base_frame_candidates_.push_back(trimmed);
      }
    }
    pending_frame_token_.clear();
  }

  bool handleReloadParams(std_srvs::Trigger::Request & /*req*/,
                          std_srvs::Trigger::Response & res)
  {
    // Rolling-map dimensions and spline allocation stay launch-time-only. The
    // following values are safe to change while the robot is stopped or moving.
    const double old_robot_radius = robot_radius_;
    const double old_body_half_length = body_half_length_;
    const double old_body_half_width = body_half_width_;
    const double old_body_margin = body_margin_;
    const double old_max_step = max_step_;
    const double old_max_slope = max_slope_;
    const double old_plan_budget_ms = plan_budget_ms_;
    const int old_detour_max_expansions = detour_max_expansions_;
    const bool old_require_observed_detour = require_observed_detour_;
    const double old_tf_timeout = tf_lookup_timeout_;
    const double old_cloud_timeout = cloud_timeout_;
    const double old_pose_timeout = pose_timeout_;
    const double old_lookahead = lookahead_distance_;
    const double old_goal_arrival = goal_arrival_distance_;
    const double old_inflation = obstacle_inflation_cells_;
    const double old_opt_step = opt_step_size_;
    const int old_opt_iter = opt_max_iter_;
    const double old_w_collision = w_collision_;
    const double old_w_global_path = w_global_path_;
    const double old_clearance = min_path_clearance_m_;
    const double old_corridor = max_lateral_corridor_m_;
    const double old_length_ratio = max_path_length_ratio_;
    const double old_z_global = max_z_deviation_from_global_;
    const int old_wait_enter = wait_enter_count_;
    const int old_wait_exit = wait_exit_count_;
    const std::string old_working_frame = working_frame_;
    const std::string old_base_frame = base_frame_;
    const std::string old_candidates = base_frame_candidates_csv_;

    pnh_.param<double>("robot_radius", robot_radius_, robot_radius_);
    pnh_.param<double>("body_half_length", body_half_length_, body_half_length_);
    pnh_.param<double>("body_half_width", body_half_width_, body_half_width_);
    pnh_.param<double>("body_margin", body_margin_, body_margin_);
    pnh_.param<double>("max_step", max_step_, max_step_);
    pnh_.param<double>("max_slope", max_slope_, max_slope_);
    pnh_.param<double>("plan_budget_ms", plan_budget_ms_, plan_budget_ms_);
    pnh_.param<int>("detour_max_expansions", detour_max_expansions_, detour_max_expansions_);
    pnh_.param<bool>("require_observed_detour", require_observed_detour_, require_observed_detour_);
    pnh_.param<double>("tf_lookup_timeout", tf_lookup_timeout_, tf_lookup_timeout_);
    pnh_.param<double>("cloud_timeout", cloud_timeout_, cloud_timeout_);
    pnh_.param<double>("pose_timeout", pose_timeout_, pose_timeout_);
    pnh_.param<double>("lookahead_distance", lookahead_distance_, lookahead_distance_);
    pnh_.param<double>("goal_arrival_distance", goal_arrival_distance_, goal_arrival_distance_);
    pnh_.param<double>("obstacle_inflation_cells", obstacle_inflation_cells_, obstacle_inflation_cells_);
    pnh_.param<double>("opt_step_size", opt_step_size_, opt_step_size_);
    pnh_.param<int>("opt_max_iter", opt_max_iter_, opt_max_iter_);
    pnh_.param<double>("w_collision", w_collision_, w_collision_);
    pnh_.param<double>("w_global_path", w_global_path_, w_global_path_);
    pnh_.param<double>("min_path_clearance_m", min_path_clearance_m_, min_path_clearance_m_);
    pnh_.param<double>("max_lateral_corridor_m", max_lateral_corridor_m_, max_lateral_corridor_m_);
    pnh_.param<double>("max_path_length_ratio", max_path_length_ratio_, max_path_length_ratio_);
    pnh_.param<double>("max_z_deviation_from_global", max_z_deviation_from_global_, max_z_deviation_from_global_);
    pnh_.param<int>("wait_enter_count", wait_enter_count_, wait_enter_count_);
    pnh_.param<int>("wait_exit_count", wait_exit_count_, wait_exit_count_);
    pnh_.param<std::string>("working_frame", working_frame_, working_frame_);
    pnh_.param<std::string>("base_frame", base_frame_, base_frame_);
    pnh_.param<std::string>("base_frame_candidates", base_frame_candidates_csv_, base_frame_candidates_csv_);

    const bool valid =
      std::isfinite(robot_radius_) && robot_radius_ > 0.05 && robot_radius_ < 1.0 &&
      std::isfinite(body_half_length_) && body_half_length_ > 0.1 && body_half_length_ < 2.0 &&
      std::isfinite(body_half_width_) && body_half_width_ > 0.1 && body_half_width_ < 2.0 &&
      std::isfinite(body_margin_) && body_margin_ >= 0.0 && body_margin_ < 0.5 &&
      std::isfinite(max_step_) && max_step_ > 0.0 && max_step_ < 1.0 &&
      std::isfinite(max_slope_) && max_slope_ >= 0.0 && max_slope_ < 3.0 &&
      std::isfinite(plan_budget_ms_) && plan_budget_ms_ >= 1.0 && plan_budget_ms_ <= 200.0 &&
      detour_max_expansions_ > 0 && detour_max_expansions_ <= 100000 &&
      std::isfinite(tf_lookup_timeout_) && tf_lookup_timeout_ > 0.0 && tf_lookup_timeout_ <= 2.0 &&
      std::isfinite(cloud_timeout_) && cloud_timeout_ > 0.0 && cloud_timeout_ <= 10.0 &&
      std::isfinite(pose_timeout_) && pose_timeout_ > 0.0 && pose_timeout_ <= 10.0 &&
      std::isfinite(lookahead_distance_) && lookahead_distance_ > 0.1 && lookahead_distance_ <= 10.0 &&
      std::isfinite(goal_arrival_distance_) && goal_arrival_distance_ > 0.05 && goal_arrival_distance_ <= 2.0 &&
      std::isfinite(obstacle_inflation_cells_) && obstacle_inflation_cells_ >= 0.0 && obstacle_inflation_cells_ <= 20.0 &&
      std::isfinite(opt_step_size_) && opt_step_size_ > 0.0 && opt_step_size_ <= 1.0 &&
      opt_max_iter_ > 0 && opt_max_iter_ <= 100 &&
      std::isfinite(w_collision_) && w_collision_ >= 0.0 &&
      std::isfinite(w_global_path_) && w_global_path_ >= 0.0 &&
      std::isfinite(min_path_clearance_m_) && min_path_clearance_m_ >= 0.0 && min_path_clearance_m_ <= 2.0 &&
      std::isfinite(max_lateral_corridor_m_) && max_lateral_corridor_m_ > 0.0 && max_lateral_corridor_m_ <= 10.0 &&
      std::isfinite(max_path_length_ratio_) && max_path_length_ratio_ >= 1.0 && max_path_length_ratio_ <= 10.0 &&
      std::isfinite(max_z_deviation_from_global_) && max_z_deviation_from_global_ >= 0.0 && max_z_deviation_from_global_ <= 5.0 &&
      wait_enter_count_ > 0 && wait_enter_count_ <= 100 && wait_exit_count_ > 0 && wait_exit_count_ <= 100 &&
      !working_frame_.empty() && !base_frame_.empty();
    if (!valid) {
      robot_radius_ = old_robot_radius; body_half_length_ = old_body_half_length;
      body_half_width_ = old_body_half_width; body_margin_ = old_body_margin;
      max_step_ = old_max_step; max_slope_ = old_max_slope;
      plan_budget_ms_ = old_plan_budget_ms; detour_max_expansions_ = old_detour_max_expansions;
      require_observed_detour_ = old_require_observed_detour; tf_lookup_timeout_ = old_tf_timeout;
      cloud_timeout_ = old_cloud_timeout; pose_timeout_ = old_pose_timeout;
      lookahead_distance_ = old_lookahead; goal_arrival_distance_ = old_goal_arrival;
      obstacle_inflation_cells_ = old_inflation; opt_step_size_ = old_opt_step;
      opt_max_iter_ = old_opt_iter; w_collision_ = old_w_collision; w_global_path_ = old_w_global_path;
      min_path_clearance_m_ = old_clearance; max_lateral_corridor_m_ = old_corridor;
      max_path_length_ratio_ = old_length_ratio; max_z_deviation_from_global_ = old_z_global;
      wait_enter_count_ = old_wait_enter; wait_exit_count_ = old_wait_exit;
      working_frame_ = old_working_frame; base_frame_ = old_base_frame;
      base_frame_candidates_csv_ = old_candidates; rebuildBaseFrameCandidates();
      res.success = false;
      res.message = "rejected unsafe local planner parameters; previous values remain active";
      ROS_ERROR("[local_planner] rejected live parameter reload");
      return true;
    }
    rebuildBaseFrameCandidates();
    block_streak_ = 0;
    clear_streak_ = 0;
    res.success = true;
    res.message = "local planner parameters reloaded";
    ROS_WARN("[local_planner] live parameters reloaded: budget=%.1fms lookahead=%.2fm clearance=%.2fm",
      plan_budget_ms_, lookahead_distance_, min_path_clearance_m_);
    return true;
  }

  // ---------------------------------------------------------------------------
  // 参数读取
  // ---------------------------------------------------------------------------
  void loadParams()
  {
    // I/O 与坐标系
    pnh_.param<std::string>("local_cloud_topic", local_cloud_topic_, "/cloud_registered");
    pnh_.param<std::string>("global_path_topic", global_path_topic_, "/planned_path");
    pnh_.param<std::string>("local_path_topic", local_path_topic_, "/local_planned_path");
    pnh_.param<std::string>("elevation_marker_topic", elevation_marker_topic_,
      "/local_planner/elevation_markers");
    pnh_.param<std::string>("obstacle_marker_topic", obstacle_marker_topic_,
      "/local_planner/obstacle_markers");
    pnh_.param<std::string>("ctrl_points_marker_topic", ctrl_points_marker_topic_,
      "/local_planner/ctrl_points");
    pnh_.param<std::string>("target_marker_topic", target_marker_topic_,
      "/local_planner/local_target");
    pnh_.param<std::string>("planner_status_topic", planner_status_topic_,
      "/local_planner/status");
    pnh_.param<std::string>("nav_status_topic", nav_status_topic_,
      "/navigation_status");
    pnh_.param<std::string>("working_frame", working_frame_, "map");
    pnh_.param<std::string>("base_frame", base_frame_, "base_link");
    pnh_.param<std::string>("base_frame_candidates", base_frame_candidates_csv_,
      "base_link,base_footprint,aft_mapped");
    pnh_.param<double>("tf_lookup_timeout", tf_lookup_timeout_, 0.05);
    pnh_.param<double>("cloud_timeout", cloud_timeout_, 0.5);
    pnh_.param<double>("pose_timeout", pose_timeout_, 0.3);
    pnh_.param<double>("plan_budget_ms", plan_budget_ms_, 65.0);
    pnh_.param<double>("body_half_length", body_half_length_, 0.6);
    pnh_.param<double>("body_half_width", body_half_width_, 0.45);
    pnh_.param<double>("body_margin", body_margin_, 0.05);
    pnh_.param<int>("detour_max_expansions", detour_max_expansions_, 6000);
    pnh_.param<bool>("require_observed_detour", require_observed_detour_, true);
    pnh_.param<double>("max_step", max_step_, 0.075);
    pnh_.param<double>("max_slope", max_slope_, 0.30);
    pnh_.param<double>("no_progress_timeout", no_progress_timeout_, 12.0);

    // 高程图（2.5D rolling window）
    pnh_.param<double>("cell_resolution", cell_resolution_, 0.10);
    pnh_.param<double>("map_size_m", map_size_m_, 10.0);
    pnh_.param<double>("point_z_min_rel_robot", point_z_min_rel_robot_, -1.0);
    pnh_.param<double>("point_z_max_rel_robot", point_z_max_rel_robot_, 2.0);
    pnh_.param<double>("variance_obstacle_threshold", variance_obstacle_threshold_, 0.08);
    pnh_.param<double>("height_diff_obstacle_threshold", height_diff_obstacle_threshold_, 0.45);
    pnh_.param<int>("min_points_per_cell", min_points_per_cell_, 3);
    pnh_.param<bool>("obstacle_require_variance_and_height", obstacle_require_variance_and_height_, false);
    pnh_.param<bool>("filter_isolated_obstacle_cells", filter_isolated_obstacle_cells_, true);
    pnh_.param<int>("isolated_obstacle_max_neighbors", isolated_obstacle_max_neighbors_, 2);
    // 障碍簇密度确认（点密度统计）：对 raw 障碍 cell 做 8 连通聚类，
    // 只有「簇面积足够大」或「簇内点数足够多（密度高）」的簇才算真实障碍；
    // 零散、稀疏的小簇视为噪点忽略，不触发避障/等待。
    //   丢弃条件 = 簇 cell 数 < min_obstacle_cluster_cells
    //              且 簇内点数 < min_obstacle_cluster_points
    // 这样细而密的真实障碍（杆件/桌腿：cell 少但点多）仍会保留。
    pnh_.param<bool>("enable_obstacle_cluster_filter", enable_obstacle_cluster_filter_, true);
    pnh_.param<int>("min_obstacle_cluster_cells", min_obstacle_cluster_cells_, 3);
    pnh_.param<int>("min_obstacle_cluster_points", min_obstacle_cluster_points_, 25);
    pnh_.param<double>("cell_decay_alpha", cell_decay_alpha_, 0.0);
    pnh_.param<double>("max_cell_age_sec", max_cell_age_sec_, 8.0);
    // 双桶滚动统计窗口：每个 cell 的高度统计只保留最近 2 个窗口（当前 + 上一）。
    // 行人等动态障碍离开后，其残留的 h_max/h_min 会随窗口滚动被丢弃，
    // 障碍在 ~2*cell_refresh_sec 内自动清除（旧实现统计无限累积，鬼影永不消失）。
    pnh_.param<double>("cell_refresh_sec", cell_refresh_sec_, 3.0);
    if (cell_refresh_sec_ < 0.5) cell_refresh_sec_ = 0.5;
    // 可视化是否显示按机器人半径膨胀后的障碍。false（默认）只画真实障碍 cell，
    // 避免室内狭窄环境里膨胀圈把整张地图刷红（规划仍使用膨胀后的距离场）。
    pnh_.param<bool>("visualize_inflated_obstacles", visualize_inflated_obstacles_, false);
    pnh_.param<int>("max_points_per_cloud", max_points_per_cloud_, 80000);

    // 障碍膨胀（按机器人 footprint）
    pnh_.param<double>("robot_radius", robot_radius_, 0.25);
    pnh_.param<double>("obstacle_inflation_cells", obstacle_inflation_cells_, 1);

    // 局部目标 / 全局路径
    pnh_.param<double>("lookahead_distance", lookahead_distance_, 3.0);
    pnh_.param<double>("min_replan_distance", min_replan_distance_, 0.20);
    pnh_.param<double>("goal_arrival_distance", goal_arrival_distance_, 0.30);
    pnh_.param<int>("global_path_search_radius_cells", global_path_search_radius_cells_, 6);

    // B 样条 / 优化
    pnh_.param<int>("n_control_points", n_control_points_, 10);
    if (n_control_points_ < 6) n_control_points_ = 6;
    pnh_.param<int>("n_spline_samples", n_spline_samples_, 60);
    if (n_spline_samples_ < 8) n_spline_samples_ = 8;
    pnh_.param<int>("opt_max_iter", opt_max_iter_, 30);
    pnh_.param<double>("opt_step_size", opt_step_size_, 0.05);
    pnh_.param<double>("opt_momentum", opt_momentum_, 0.85);
    pnh_.param<double>("opt_grad_clip", opt_grad_clip_, 2.0);
    pnh_.param<double>("opt_step_decay", opt_step_decay_, 1.0);

    pnh_.param<double>("w_smooth", w_smooth_, 8.0);
    pnh_.param<double>("w_collision", w_collision_, 25.0);
    pnh_.param<double>("w_kinematic", w_kinematic_, 1.0);
    pnh_.param<double>("w_global_path", w_global_path_, 18.0);
    pnh_.param<double>("collision_safe_radius_m", collision_safe_radius_m_, 0.40);
    pnh_.param<double>("max_curvature", max_curvature_, 4.0);
    pnh_.param<double>("init_first_segment_pull", init_first_segment_pull_, 0.4);

    // 全局路径走廊 / 合理性约束
    pnh_.param<double>("max_lateral_corridor_m", max_lateral_corridor_m_, 1.0);
    pnh_.param<double>("max_path_length_ratio", max_path_length_ratio_, 1.45);
    pnh_.param<double>("max_z_deviation_from_global", max_z_deviation_from_global_, 0.45);
    pnh_.param<double>("max_z_deviation_from_robot", max_z_deviation_from_robot_, 1.0);
    pnh_.param<double>("segment_block_check_step_m", segment_block_check_step_m_, 0.25);
    pnh_.param<double>("segment_clearance_m", segment_clearance_m_, 0.35);
    pnh_.param<bool>("enable_global_segment_block_check", enable_global_segment_block_check_, false);
    pnh_.param<double>("segment_block_min_blocked_ratio", segment_block_min_blocked_ratio_, 0.75);

    // 局部路径碰撞校验 + 等待迟滞（确保「绕不过去就原地等待，等障碍消失再走」）
    // min_path_clearance_m: 局部路径任一点到（已按机器人半径膨胀的）障碍的距离若
    //   小于该值，则认为该路径会撞上障碍 → 触发原地等待。
    // path_collision_check_skip_m: 跳过紧贴机器人的起始弧段，避免机器人自身/近距噪点误触发。
    // wait_enter_count / wait_exit_count: 进入/退出等待所需的连续判定帧数（迟滞），
    //   退出阈值更大可避免障碍边界处的「走走停停」抖动。
    pnh_.param<double>("min_path_clearance_m", min_path_clearance_m_, 0.05);
    pnh_.param<double>("path_collision_check_skip_m", path_collision_check_skip_m_, 0.30);
    pnh_.param<int>("wait_enter_count", wait_enter_count_, 1);
    pnh_.param<int>("wait_exit_count", wait_exit_count_, 4);
    if (wait_enter_count_ < 1) wait_enter_count_ = 1;
    if (wait_exit_count_ < 1) wait_exit_count_ = 1;

    // 输出
    pnh_.param<double>("plan_frequency", plan_frequency_, 15.0);
    pnh_.param<double>("elevation_publish_frequency", elevation_publish_frequency_, 2.0);
    pnh_.param<bool>("publish_elevation_marker", publish_elevation_marker_, true);
    pnh_.param<bool>("publish_obstacle_marker", publish_obstacle_marker_, true);
    pnh_.param<bool>("publish_ctrl_points_marker", publish_ctrl_points_marker_, true);
    pnh_.param<bool>("publish_local_target_marker", publish_local_target_marker_, true);
    pnh_.param<bool>("snap_path_z_to_terrain", snap_path_z_to_terrain_, true);
    pnh_.param<double>("path_z_offset", path_z_offset_, 0.0);

    // Reject pathological allocation/iteration settings before allocating a map.
    if(!std::isfinite(cell_resolution_) || cell_resolution_<0.05 || cell_resolution_>0.5 ||
       !std::isfinite(map_size_m_) || map_size_m_<3 || map_size_m_>20 ||
       map_size_m_/cell_resolution_>240 || max_points_per_cloud_<100 || max_points_per_cloud_>200000 ||
       n_control_points_>32 || n_spline_samples_>500 || opt_max_iter_<1 || opt_max_iter_>100 ||
       cloud_timeout_<=0 || pose_timeout_<=0 || !std::isfinite(plan_budget_ms_) ||
       plan_budget_ms_<1 || plan_budget_ms_>200 || body_half_length_<=0 || body_half_width_<=0 || body_margin_<0)
      throw std::runtime_error("invalid local planner resource/geometry parameters");

    // 内部参数推导
    n_cells_ = static_cast<int>(std::ceil(map_size_m_ / std::max(1e-3, cell_resolution_)));
    if (n_cells_ < 8) n_cells_ = 8;
    half_cells_ = n_cells_ / 2;

    // base_frame 候选
    base_frame_candidates_.clear();
    base_frame_candidates_.push_back(base_frame_);
    {
      std::string current;
      for (char c : base_frame_candidates_csv_) {
        if (c == ',') {
          if (!current.empty()) {
            // 去前后空格
            size_t s = current.find_first_not_of(" \t");
            size_t e = current.find_last_not_of(" \t");
            if (s != std::string::npos) {
              std::string trimmed = current.substr(s, e - s + 1);
              if (!trimmed.empty() && std::find(base_frame_candidates_.begin(),
                base_frame_candidates_.end(), trimmed) == base_frame_candidates_.end())
                base_frame_candidates_.push_back(trimmed);
            }
            current.clear();
          }
        } else {
          current.push_back(c);
        }
      }
      if (!current.empty()) {
        size_t s = current.find_first_not_of(" \t");
        size_t e = current.find_last_not_of(" \t");
        if (s != std::string::npos) {
          std::string trimmed = current.substr(s, e - s + 1);
          if (!trimmed.empty() && std::find(base_frame_candidates_.begin(),
            base_frame_candidates_.end(), trimmed) == base_frame_candidates_.end())
            base_frame_candidates_.push_back(trimmed);
        }
      }
    }
  }

  // ---------------------------------------------------------------------------
  // 数据结构
  // ---------------------------------------------------------------------------
  // 单个统计桶：一段时间窗内的高度累计量。
  struct HeightBucket
  {
    float h_sum{0.0f};
    float h_sq_sum{0.0f};
    float h_max{-1e9f};
    float h_min{1e9f};
    int n{0};

    void reset()
    {
      h_sum = 0.0f; h_sq_sum = 0.0f;
      h_max = -1e9f; h_min = 1e9f;
      n = 0;
    }
    void addPoint(float z)
    {
      h_sum += z;
      h_sq_sum += z * z;
      h_max = std::max(h_max, z);
      h_min = std::min(h_min, z);
      n += 1;
    }
  };

  // 高程 cell：双桶滚动窗口（cur = 当前窗口，prev = 上一窗口）。
  // 障碍判定使用 cur+prev 的合并统计，因此统计记忆最长 2*cell_refresh_sec；
  // 动态物体（行人）离开后其高度残留会被自然滚出，障碍鬼影自动清除。
  struct ElevationCell
  {
    int gix{std::numeric_limits<int>::min()};
    int giy{std::numeric_limits<int>::min()};
    HeightBucket cur;
    HeightBucket prev;
    ros::Time bucket_start;
    ros::Time last_update;

    bool sameGlobal(int g_x, int g_y) const
    {
      return gix == g_x && giy == g_y;
    }
    int totalN() const { return cur.n + prev.n; }
    bool hasData() const { return totalN() > 0; }
    float meanHeight() const
    {
      const int n = totalN();
      return n > 0 ? (cur.h_sum + prev.h_sum) / static_cast<float>(n) : 0.0f;
    }
    float varianceHeight() const
    {
      const int n = totalN();
      if (n < 2) return 0.0f;
      const float mean = meanHeight();
      const float ms = (cur.h_sq_sum + prev.h_sq_sum) / static_cast<float>(n);
      const float v = ms - mean * mean;
      return v > 0.0f ? v : 0.0f;
    }
    float heightDiff() const
    {
      if (totalN() <= 0) return 0.0f;
      const float hmax = std::max(cur.n > 0 ? cur.h_max : -1e9f,
                                  prev.n > 0 ? prev.h_max : -1e9f);
      const float hmin = std::min(cur.n > 0 ? cur.h_min : 1e9f,
                                  prev.n > 0 ? prev.h_min : 1e9f);
      return std::max(0.0f, hmax - hmin);
    }
    // 时间窗滚动：prev <- cur，cur 清零。
    void rotate(const ros::Time & now)
    {
      prev = cur;
      cur.reset();
      bucket_start = now;
    }
    void reset(int g_x, int g_y)
    {
      gix = g_x; giy = g_y;
      cur.reset();
      prev.reset();
      bucket_start = ros::Time(0);
      last_update = ros::Time(0);
    }
  };

  void allocMap()
  {
    cells_.assign(static_cast<std::size_t>(n_cells_) * n_cells_, ElevationCell());
    obstacle_mask_.assign(static_cast<std::size_t>(n_cells_) * n_cells_, 0);
    raw_obstacle_mask_.assign(static_cast<std::size_t>(n_cells_) * n_cells_, 0);
    dist_to_obstacle_.assign(static_cast<std::size_t>(n_cells_) * n_cells_,
      std::numeric_limits<float>::infinity());
  }

  // 把全局 cell 索引映射到环形缓冲数组下标。
  std::size_t bufIdx(int gix, int giy) const
  {
    return static_cast<std::size_t>(wrapMod(gix, n_cells_)) * n_cells_
         + static_cast<std::size_t>(wrapMod(giy, n_cells_));
  }

  // 世界坐标 (x,y) -> 全局 cell 索引 (gix,giy)
  void worldToGlobal(double x, double y, int & gix, int & giy) const
  {
    gix = static_cast<int>(std::floor(x / cell_resolution_));
    giy = static_cast<int>(std::floor(y / cell_resolution_));
  }

  // 全局 cell 索引 -> 中心世界坐标
  void globalToWorld(int gix, int giy, double & x, double & y) const
  {
    x = (static_cast<double>(gix) + 0.5) * cell_resolution_;
    y = (static_cast<double>(giy) + 0.5) * cell_resolution_;
  }

  // 检查当前全局 cell 是否在「机器人为中心」的滑动窗口内（用于读取查询）。
  bool insideWindow(int gix, int giy) const
  {
    const int min_x = robot_gix_ - half_cells_;
    const int max_x = robot_gix_ + (n_cells_ - half_cells_) - 1;
    const int min_y = robot_giy_ - half_cells_;
    const int max_y = robot_giy_ + (n_cells_ - half_cells_) - 1;
    return gix >= min_x && gix <= max_x && giy >= min_y && giy <= max_y;
  }

  // ---------------------------------------------------------------------------
  // 回调
  // ---------------------------------------------------------------------------
  void onGlobalPath(const nav_msgs::Path::ConstPtr & msg)
  {
    std::lock_guard<std::mutex> lk(path_mutex_);
    if(msg->poses.size()>20000 || (!msg->poses.empty() && msg->header.frame_id!=working_frame_)) {
      have_global_path_=false;publishHold("invalid_path_frame_or_size");return;
    }
    for(const auto& p:msg->poses) if(!std::isfinite(p.pose.position.x)||!std::isfinite(p.pose.position.y)||
        !std::isfinite(p.pose.position.z)) {have_global_path_=false;publishHold("invalid_path");return;}
    global_path_ = *msg;
    stalled_=false;progress_initialized_=false;
    if (msg->poses.empty()) {
      ROS_INFO_THROTTLE(2.0, "[local_planner] global path cleared.");
      have_global_path_ = false;
      // 停止导航（全局路径被清空）时：同步清空 latched 的局部路径，复位等待
      // 迟滞并把状态归位为 idle。否则旧的局部路径 / waiting_obstacle 状态会
      // latched 残留，影响网页刷新后的显示，也会让控制器带着过期的暂停标记
      // 进入下一次导航。
      resetWaitState();
      nav_msgs::Path empty;
      empty.header.stamp = ros::Time::now();
      empty.header.frame_id = working_frame_;
      local_path_pub_.publish(empty);
      publishPlannerStatus("idle");
      return;
    }
    have_global_path_ = true;
    ROS_INFO_THROTTLE(2.0, "[local_planner] received global path with %zu poses (frame=%s).",
      msg->poses.size(), msg->header.frame_id.c_str());
  }

  // 控制器导航状态（latched，code 形如 "navigating: ..."）。只有处于「确认/导航/
  // 等待避障/到位对齐」这些活跃阶段时，局部障碍/高程 marker 才有意义；一旦回到
  // idle / stopped / goal_reached 等终止态，就把红色障碍栅格视为失效并清空。
  void onNavStatus(const std_msgs::String::ConstPtr & msg)
  {
    std::string code = msg ? msg->data : std::string();
    const std::size_t sep = code.find_first_of(":| ");
    if (sep != std::string::npos) code = code.substr(0, sep);
    const bool active =
      code == "navigating" || code == "awaiting_confirm" ||
      code == "waiting_obstacle" || code == "goal_xy_reached";
    nav_active_.store(active);
  }

  void onCloud(const sensor_msgs::PointCloud2::ConstPtr & msg)
  {
    const ros::WallTime started=ros::WallTime::now();
    if (!msg || !geonav3d::validXYZ(*msg) || !geonav3d::fresh(ros::Time::now().toSec(),msg->header.stamp.toSec(),cloud_timeout_)) {
      map_ready_=false;return;
    }

    // 1. 取机器人位姿（working_frame 下）
    Eigen::Vector3d robot_xyz;
    double robot_yaw = 0.0;
    if (!lookupRobotPose(robot_xyz, robot_yaw)) {
      return;
    }

    // 2. 准备「点云 frame -> working_frame」TF
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    Eigen::Vector3d t = Eigen::Vector3d::Zero();
    if (msg->header.frame_id != working_frame_) {
      geometry_msgs::TransformStamped tf_stamped;
      try {
        tf_stamped = tf_buffer_.lookupTransform(working_frame_, msg->header.frame_id,
          msg->header.stamp, ros::Duration(tf_lookup_timeout_));
      } catch (const tf2::TransformException & ex) {
        ROS_WARN_THROTTLE(2.0,
          "[local_planner] TF %s -> %s failed: %s",
          msg->header.frame_id.c_str(), working_frame_.c_str(), ex.what());
        return;
      }
      tf2::Quaternion q(
        tf_stamped.transform.rotation.x, tf_stamped.transform.rotation.y,
        tf_stamped.transform.rotation.z, tf_stamped.transform.rotation.w);
      tf2::Matrix3x3 M(q);
      for (int i = 0; i < 3; ++i) {
        tf2::Vector3 row = M.getRow(i);
        R(i, 0) = row.x(); R(i, 1) = row.y(); R(i, 2) = row.z();
      }
      t.x() = tf_stamped.transform.translation.x;
      t.y() = tf_stamped.transform.translation.y;
      t.z() = tf_stamped.transform.translation.z;
    }

    // 3. 加锁后更新地图
    std::lock_guard<std::mutex> lk(map_mutex_);

    // 滑动窗口：把全局 cell 中心固定为当前机器人位置。
    int new_gix = 0, new_giy = 0;
    worldToGlobal(robot_xyz.x(), robot_xyz.y(), new_gix, new_giy);
    if (!robot_gix_inited_ ||
        std::abs(new_gix - robot_gix_) > 0 || std::abs(new_giy - robot_giy_) > 0) {
      robot_gix_ = new_gix;
      robot_giy_ = new_giy;
      robot_gix_inited_ = true;
    }

    // 截取点云：跳过 NaN / 高度超出 / 距离超出窗口
    const double z_lo = robot_xyz.z() + point_z_min_rel_robot_;
    const double z_hi = robot_xyz.z() + point_z_max_rel_robot_;
    const double xy_radius = static_cast<double>(half_cells_) * cell_resolution_;
    const double xy_radius_sq = xy_radius * xy_radius;

    sensor_msgs::PointCloud2ConstIterator<float> it_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(*msg, "z");

    int processed = 0;
    input_points_=std::size_t(msg->width)*msg->height;
    const std::size_t stride=geonav3d::sampleStride(input_points_,max_points_per_cloud_);
    const ros::Time now = ros::Time::now();
    std::size_t finite_points=0;
    for (std::size_t index=0; index<input_points_;
         it_x+=std::min(stride,input_points_-index),it_y+=std::min(stride,input_points_-index),
         it_z+=std::min(stride,input_points_-index),index+=stride) {
      const float px_in = *it_x;
      const float py_in = *it_y;
      const float pz_in = *it_z;
      if (!std::isfinite(px_in) || !std::isfinite(py_in) || !std::isfinite(pz_in)) {
        continue;
      }
      ++finite_points;
      double px = px_in, py = py_in, pz = pz_in;
      if (msg->header.frame_id != working_frame_) {
        px = R(0,0) * px_in + R(0,1) * py_in + R(0,2) * pz_in + t.x();
        py = R(1,0) * px_in + R(1,1) * py_in + R(1,2) * pz_in + t.y();
        pz = R(2,0) * px_in + R(2,1) * py_in + R(2,2) * pz_in + t.z();
      }
      if (pz < z_lo || pz > z_hi) continue;
      const double dxr = px - robot_xyz.x();
      const double dyr = py - robot_xyz.y();
      if (dxr * dxr + dyr * dyr > xy_radius_sq) continue;
      const double bx=std::cos(robot_yaw)*dxr+std::sin(robot_yaw)*dyr;
      const double by=-std::sin(robot_yaw)*dxr+std::cos(robot_yaw)*dyr;
      if(std::abs(bx)<body_half_length_ && std::abs(by)<body_half_width_ && pz>robot_xyz.z()-0.20)continue;

      int gix = 0, giy = 0;
      worldToGlobal(px, py, gix, giy);
      if (!insideWindow(gix, giy)) continue;

      ElevationCell & cell = cells_[bufIdx(gix, giy)];
      if (!cell.sameGlobal(gix, giy)) {
        cell.reset(gix, giy);
      }
      // 双桶滚动：当前窗口超时则滚动（prev <- cur），限制统计记忆时长，
      // 使动态障碍（行人）离开后能被后续观测覆盖并自动清除。
      if (cell.bucket_start.isZero()) {
        cell.bucket_start = now;
      } else if ((now - cell.bucket_start).toSec() > cell_refresh_sec_) {
        cell.rotate(now);
      }
      cell.cur.addPoint(static_cast<float>(pz));
      cell.last_update = now;
      ++processed;
    }

    last_cloud_stamp_ = msg->header.stamp;
    last_cloud_wall_=ros::WallTime::now();
    map_ready_ = finite_points>0;
    sampled_points_=processed;cloud_ms_=(ros::WallTime::now()-started).toSec()*1000;
  }

  void onPublishMapTimer(const ros::TimerEvent &)
  {
    if (!publish_elevation_marker_ && !publish_obstacle_marker_) return;
    publishElevationMarkers();
  }

  void onPlanTimer(const ros::TimerEvent &)
  {
    plan_started_=ros::WallTime::now();expanded_=0;
    try {
      onPlanTimerImpl();
    } catch (const std::exception & ex) {
      publishHold("planner_exception");
      ROS_WARN_THROTTLE(2.0, "[local_planner] plan exception: %s", ex.what());
    }
    const double ms=(ros::WallTime::now()-plan_started_).toSec()*1000;
    if(ms>plan_budget_ms_)publishHold("planner_deadline");
    std_msgs::String metrics;std::ostringstream out;
    out<<"{\"plan_ms\":"<<ms<<",\"cloud_ms\":"<<cloud_ms_<<",\"input_points\":"<<input_points_
       <<",\"used_points\":"<<sampled_points_<<",\"grid_cells\":"<<cells_.size()
       <<",\"expanded\":"<<expanded_<<",\"state\":\""<<last_planner_status_<<"\"}";
    metrics.data=out.str();diagnostics_pub_.publish(metrics);
  }

  // 等待状态迟滞：进入等待用较小阈值（安全优先，发现绕不过去就尽快停车），
  // 退出等待用较大阈值（需连续多帧确认通畅，避免障碍边界处反复走停抖动）。
  bool updateWaitHysteresis(bool blocked_now)
  {
    if (blocked_now) {
      ++block_streak_;
      clear_streak_ = 0;
    } else {
      ++clear_streak_;
      block_streak_ = 0;
    }
    if (!waiting_state_) {
      if (block_streak_ >= wait_enter_count_) waiting_state_ = true;
    } else {
      if (clear_streak_ >= wait_exit_count_) waiting_state_ = false;
    }
    return waiting_state_;
  }

  // 数据失效或任务重置时清除等待迟滞与路径缓存。
  void resetWaitState()
  {
    block_streak_ = 0;
    clear_streak_ = 0;
    waiting_state_ = false;
    has_last_good_local_path_ = false;
  }

  bool expired() const {return (ros::WallTime::now()-plan_started_).toSec()*1000>=plan_budget_ms_;}

  void publishHold(const std::string& reason) {
    resetWaitState();
    publishPlannerStatus("waiting_obstacle:"+reason);
    nav_msgs::Path empty;empty.header.frame_id=working_frame_;empty.header.stamp=ros::Time::now();
    local_path_pub_.publish(empty);
  }

  void onPlanTimerImpl()
  {
    nav_msgs::Path global;
    {std::lock_guard<std::mutex> lk(path_mutex_);
      if(!have_global_path_ || global_path_.poses.empty()) {publishPlannerStatus("idle");return;}
      global=global_path_;
    }
    if(!map_ready_ || !geonav3d::fresh(ros::Time::now().toSec(),last_cloud_stamp_.toSec(),cloud_timeout_) ||
       (ros::WallTime::now()-last_cloud_wall_).toSec()>cloud_timeout_) {publishHold("cloud_stale");return;}
    Eigen::Vector3d robot;double yaw=0;
    if(!lookupRobotPose(robot,yaw)) {publishHold("pose_stale");return;}
    if(stalled_) {publishHold("no_progress");return;}
    if(!progress_initialized_ || last_planner_status_!="tracking" || !nav_active_.load() ||
       (robot-progress_pose_).norm()>.06 || std::abs(normalizeAngle(yaw-progress_yaw_))>.10) {
      progress_pose_=robot;progress_yaw_=yaw;progress_wall_=ros::WallTime::now();progress_initialized_=true;
    } else if(no_progress_timeout_>0 && (ros::WallTime::now()-progress_wall_).toSec()>no_progress_timeout_) {
      stalled_=true;publishHold("no_progress");return;
    }
    robot_world_x_=robot.x();robot_world_y_=robot.y();robot_yaw_=yaw;
    std::lock_guard<std::mutex> lk(map_mutex_);
    GlobalPathWindow win;
    if(!selectLocalTargetWindow(global,robot,win)) {publishHold("no_local_target");return;}
    terrain_reference_begin_=win.nearest_idx;terrain_reference_end_=win.target_idx;
    ageOutCells();computeObstacleMask();computeDistanceTransform();
    if(expired()) {publishHold("planner_deadline");return;}
    nav_msgs::Path path;
    std::vector<Eigen::Vector3d> points;
    // Final approach is checked against the same fresh map and footprint.
    if((win.target-robot).head<2>().norm()<=goal_arrival_distance_) {
      path=extractGlobalCorridorSegment(global,win);
      geometry_msgs::PoseStamped start;start.header=path.header;start.pose.position.x=robot.x();
      start.pose.position.y=robot.y();start.pose.position.z=robot.z();start.pose.orientation.w=1;
      path.poses.insert(path.poses.begin(),start);
    } else {
      initControlPoints(robot,yaw,win,global,points);
      optimizeControlPoints(points,win,global);
      path=sampleBSplinePath(points,robot.z());
    }
    auto connectGoal=[&](nav_msgs::Path& candidate) {
      if(win.target_idx!=static_cast<int>(global.poses.size())-1 || candidate.poses.empty())return;
      auto goal=global.poses.back();goal.header=candidate.header;
      const auto& last=candidate.poses.back().pose.position;
      if(std::hypot(last.x-goal.pose.position.x,last.y-goal.pose.position.y)>1e-6)
        candidate.poses.push_back(goal);
      else candidate.poses.back()=goal;
    };
    // Include the true endpoint before validation so a failed spline connection
    // can use the same detour fallback, rather than getting stuck at the goal.
    connectGoal(path);
    PathValidation validation=validateLocalPath(path,global,win,robot);
    if(!validation.ok && !expired()) {
      path=searchDetour(global,win,robot);
      connectGoal(path);
      validation=validateLocalPath(path,global,win,robot);
    }
    if(expired()) {publishHold("planner_deadline");return;}
    const bool waiting=updateWaitHysteresis(!validation.ok);
    if(!validation.ok || waiting) {
      publishWaitState(global,win,robot,validation.ok?"clearing":validation.reason);return;
    }
    if(expired()) {publishHold("planner_deadline");return;}
    publishPath(path,robot.z());publishPlannerStatus("tracking");
    if(publish_ctrl_points_marker_ && !points.empty() && ctrl_points_marker_pub_.getNumSubscribers())publishCtrlPointsMarker(points);
    if(publish_local_target_marker_ && target_marker_pub_.getNumSubscribers())publishLocalTargetMarker(win.target);
  }

  nav_msgs::Path searchDetour(const nav_msgs::Path& global,const GlobalPathWindow& win,const Eigen::Vector3d& robot) {
    nav_msgs::Path path;path.header.frame_id=working_frame_;path.header.stamp=ros::Time::now();
    const int x0=robot_gix_-half_cells_,y0=robot_giy_-half_cells_;
    auto index=[&](double x,double y){int gx,gy;worldToGlobal(x,y,gx,gy);
      return insideWindow(gx,gy)?(gy-y0)*n_cells_+gx-x0:-1;};
    std::vector<int8_t> cache(n_cells_*n_cells_,-1);
    auto allowed=[&](int i){
      if(cache[i]>=0)return cache[i]!=0;
      int gx=x0+i%n_cells_,gy=y0+i/n_cells_;double x,y;globalToWorld(gx,gy,x,y);
      const auto& cell=cells_[bufIdx(gx,gy)];
      bool observed=cell.sameGlobal(gx,gy)&&cell.totalN()>=min_points_per_cell_;
      // Search can turn at grid vertices; a circumscribed footprint protects corners.
      const double extra=std::max(0.0,std::hypot(body_half_length_,body_half_width_)+body_margin_-robot_radius_);
      bool ok=queryDistanceFieldWorld(x,y)>=extra+min_path_clearance_m_ &&
        lateralDistanceToGlobalSegment(global,win.nearest_idx,win.target_idx,x,y)<=max_lateral_corridor_m_ &&
        (!require_observed_detour_||observed);
      if(observed)ok=ok&&std::abs(cell.meanHeight()-zAtClosestOnGlobalSegment(global,win.nearest_idx,win.target_idx,x,y))<=max_z_deviation_from_global_;
      cache[i]=ok?1:0;return ok;
    };
    const auto indices=geonav3d::gridDetour(n_cells_,index(robot.x(),robot.y()),index(win.target.x(),win.target.y()),
        detour_max_expansions_,allowed,[&](){return expired();},expanded_);
    for(int i:indices){double x,y;globalToWorld(x0+i%n_cells_,y0+i/n_cells_,x,y);
      geometry_msgs::PoseStamped pose;pose.header=path.header;pose.pose.position.x=x;pose.pose.position.y=y;
      pose.pose.position.z=zAtClosestOnGlobalSegment(global,win.nearest_idx,win.target_idx,x,y);pose.pose.orientation.w=1;
      path.poses.push_back(pose);
    }
    if(!path.poses.empty()) {
      path.poses.front().pose.position.x=robot.x();path.poses.front().pose.position.y=robot.y();
      path.poses.back().pose.position.x=win.target.x();path.poses.back().pose.position.y=win.target.y();
    }
    return path;
  }

  // ---------------------------------------------------------------------------
  // 机器人位姿
  // ---------------------------------------------------------------------------
  bool lookupRobotPose(Eigen::Vector3d & xyz, double & yaw)
  {
    std::string last_error;
    for (const auto & frame : base_frame_candidates_) {
      try {
        const auto tf = tf_buffer_.lookupTransform(working_frame_, frame,
          ros::Time(0), ros::Duration(tf_lookup_timeout_));
        if(!tf.header.stamp.isZero() && !geonav3d::fresh(ros::Time::now().toSec(),tf.header.stamp.toSec(),pose_timeout_))continue;
        xyz.x() = tf.transform.translation.x;
        xyz.y() = tf.transform.translation.y;
        xyz.z() = tf.transform.translation.z;
        yaw = tf2::getYaw(tf.transform.rotation);
        if (active_base_frame_ != frame) {
          active_base_frame_ = frame;
          ROS_INFO("[local_planner] base frame: %s", frame.c_str());
        }
        return true;
      } catch (const tf2::TransformException & ex) {
        last_error = ex.what();
      }
    }
    ROS_WARN_THROTTLE(2.0, "[local_planner] TF %s -> base failed: %s",
      working_frame_.c_str(), last_error.c_str());
    return false;
  }

  // ---------------------------------------------------------------------------
  // 高程图维护
  // ---------------------------------------------------------------------------
  void ageOutCells()
  {
    if (max_cell_age_sec_ <= 0.0) return;
    const ros::Time now = ros::Time::now();
    for (auto & c : cells_) {
      if (c.totalN() == 0) continue;
      if (c.last_update.isZero()) continue;
      if ((now - c.last_update).toSec() > max_cell_age_sec_) {
        c.reset(c.gix, c.giy);
      }
    }
  }

  void computeObstacleMask()
  {
    obstacle_mask_.assign(static_cast<std::size_t>(n_cells_) * n_cells_, 0);

    // 1) 按 variance / height-diff 判定 raw obstacle
    std::vector<uint8_t> raw(obstacle_mask_.size(), 0);
    for (int dx = -half_cells_; dx < n_cells_ - half_cells_; ++dx) {
      for (int dy = -half_cells_; dy < n_cells_ - half_cells_; ++dy) {
        const int gix = robot_gix_ + dx;
        const int giy = robot_giy_ + dy;
        const ElevationCell & c = cells_[bufIdx(gix, giy)];
        if (!c.sameGlobal(gix, giy) || c.totalN() < min_points_per_cell_) continue;
        const float var = c.varianceHeight();
        const float hdiff = c.heightDiff();
        const bool high_var = var > static_cast<float>(variance_obstacle_threshold_);
        const bool high_hdiff = hdiff > static_cast<float>(height_diff_obstacle_threshold_);
        bool is_obs = obstacle_require_variance_and_height_
          ? (high_var && high_hdiff)
          : (high_var || high_hdiff);
        // A low box/table top may have zero within-cell variance. Compare with
        // the mapped support height too, rather than silently treating it as floor.
        if(have_global_path_ && !global_path_.poses.empty()) {
          double x,y;globalToWorld(gix,giy,x,y);
          const double reference=zAtClosestOnGlobalSegment(global_path_,terrain_reference_begin_,terrain_reference_end_,x,y);
          if(lateralDistanceToGlobalSegment(global_path_,terrain_reference_begin_,terrain_reference_end_,x,y)<=max_lateral_corridor_m_+body_half_length_)
            is_obs=is_obs || (c.meanHeight()>reference+0.12 && c.meanHeight()<reference+0.8);
        }
        if (is_obs) {
          raw[bufIdx(gix, giy)] = 1;
        }
      }
    }

    if (filter_isolated_obstacle_cells_) {
      std::vector<uint8_t> opened = raw;
      const int r = std::max(1, isolated_obstacle_max_neighbors_);
      for (int dx = -half_cells_; dx < n_cells_ - half_cells_; ++dx) {
        for (int dy = -half_cells_; dy < n_cells_ - half_cells_; ++dy) {
          const int gix = robot_gix_ + dx;
          const int giy = robot_giy_ + dy;
          const std::size_t idx = bufIdx(gix, giy);
          if (!raw[idx]) continue;
          int obs_neighbors = 0;
          for (int ex = -1; ex <= 1; ++ex) {
            for (int ey = -1; ey <= 1; ++ey) {
              const int nx = gix + ex;
              const int ny = giy + ey;
              if (nx < robot_gix_ - half_cells_ || nx >= robot_gix_ + n_cells_ - half_cells_) continue;
              if (ny < robot_giy_ - half_cells_ || ny >= robot_giy_ + n_cells_ - half_cells_) continue;
              if (raw[bufIdx(nx, ny)]) ++obs_neighbors;
            }
          }
          if (obs_neighbors <= r && cells_[idx].totalN()<min_obstacle_cluster_points_) opened[idx] = 0;
        }
      }
      raw.swap(opened);
    }

    // 障碍簇密度确认：8 连通聚类后，丢弃「面积小且点数稀疏」的簇。
    // 解决"零散噪点/误判导致错误避障与规划失败"——只有沿途出现成规模、
    // 有足够点密度支撑的障碍才参与避障；稀疏散点按正常可通行处理。
    if (enable_obstacle_cluster_filter_) {
      filterObstacleClusters(raw);
    }

    // 保留一份未膨胀的真实障碍 mask（供可视化使用）。
    raw_obstacle_mask_ = raw;

    // 2) 膨胀 raw mask（考虑机器人半径）
    const int inflate_cells =
      std::max(0, static_cast<int>(std::ceil(
        robot_radius_ / cell_resolution_ + obstacle_inflation_cells_)));
    if (inflate_cells <= 0) {
      obstacle_mask_ = raw;
      obstacles_present_ = std::any_of(
        obstacle_mask_.begin(), obstacle_mask_.end(), [](uint8_t value) { return value != 0; });
      return;
    }
    for (int dx = -half_cells_; dx < n_cells_ - half_cells_; ++dx) {
      for (int dy = -half_cells_; dy < n_cells_ - half_cells_; ++dy) {
        const int gix = robot_gix_ + dx;
        const int giy = robot_giy_ + dy;
        if (!raw[bufIdx(gix, giy)]) continue;
        for (int ex = -inflate_cells; ex <= inflate_cells; ++ex) {
          for (int ey = -inflate_cells; ey <= inflate_cells; ++ey) {
            const int nx = gix + ex;
            const int ny = giy + ey;
            if (nx < robot_gix_ - half_cells_ || nx >= robot_gix_ + n_cells_ - half_cells_) continue;
            if (ny < robot_giy_ - half_cells_ || ny >= robot_giy_ + n_cells_ - half_cells_) continue;
            if (ex * ex + ey * ey > inflate_cells * inflate_cells) continue;
            obstacle_mask_[bufIdx(nx, ny)] = 1;
          }
        }
      }
    }
    obstacles_present_ = std::any_of(
      obstacle_mask_.begin(), obstacle_mask_.end(), [](uint8_t value) { return value != 0; });
  }

  // 障碍簇密度确认：对 raw 障碍 mask 做 8 连通 flood-fill 聚类，统计每个簇的
  // cell 数与簇内累计点数（点密度证据）。同时满足「cell 数不足」且「点数不足」
  // 的簇视为噪点，从 mask 中清除。调用者需持有 map_mutex_。
  void filterObstacleClusters(std::vector<uint8_t> & raw)
  {
    std::vector<uint8_t> visited(raw.size(), 0);
    std::vector<std::pair<int, int>> stack;
    std::vector<std::size_t> cluster_cells;
    int removed_clusters = 0;
    int removed_cells = 0;

    const int min_x = robot_gix_ - half_cells_;
    const int max_x = robot_gix_ + n_cells_ - half_cells_ - 1;
    const int min_y = robot_giy_ - half_cells_;
    const int max_y = robot_giy_ + n_cells_ - half_cells_ - 1;

    for (int gx = min_x; gx <= max_x; ++gx) {
      for (int gy = min_y; gy <= max_y; ++gy) {
        const std::size_t seed = bufIdx(gx, gy);
        if (!raw[seed] || visited[seed]) continue;

        // flood-fill 收集一个连通簇
        cluster_cells.clear();
        long cluster_points = 0;
        stack.clear();
        stack.emplace_back(gx, gy);
        visited[seed] = 1;
        while (!stack.empty()) {
          const auto [cx, cy] = stack.back();
          stack.pop_back();
          const std::size_t idx = bufIdx(cx, cy);
          cluster_cells.push_back(idx);
          const ElevationCell & cell = cells_[idx];
          if (cell.sameGlobal(cx, cy)) cluster_points += cell.totalN();
          for (int ex = -1; ex <= 1; ++ex) {
            for (int ey = -1; ey <= 1; ++ey) {
              if (ex == 0 && ey == 0) continue;
              const int nx = cx + ex;
              const int ny = cy + ey;
              if (nx < min_x || nx > max_x || ny < min_y || ny > max_y) continue;
              const std::size_t nidx = bufIdx(nx, ny);
              if (!raw[nidx] || visited[nidx]) continue;
              visited[nidx] = 1;
              stack.emplace_back(nx, ny);
            }
          }
        }

        const bool too_small =
          static_cast<int>(cluster_cells.size()) < min_obstacle_cluster_cells_;
        const bool too_sparse =
          cluster_points < static_cast<long>(min_obstacle_cluster_points_);
        if (too_small && too_sparse) {
          for (const std::size_t idx : cluster_cells) raw[idx] = 0;
          ++removed_clusters;
          removed_cells += static_cast<int>(cluster_cells.size());
        }
      }
    }

    if (removed_clusters > 0) {
      ROS_DEBUG_THROTTLE(5.0,
        "[local_planner] cluster filter removed %d sparse cluster(s) (%d cells) "
        "below gates (cells<%d && points<%d).",
        removed_clusters, removed_cells,
        min_obstacle_cluster_cells_, min_obstacle_cluster_points_);
    }
  }

  // 简化的两轮距离变换（squared-Euclidean approximation），结果以「米」为单位。
  void computeDistanceTransform()
  {
    const std::size_t total = static_cast<std::size_t>(n_cells_) * n_cells_;
    dist_to_obstacle_.assign(total, std::numeric_limits<float>::infinity());
    // Most terrain frames contain no obstacle cluster in the local window. Avoid
    // two full grid passes in that common case; infinity is exactly the distance
    // field semantics required by the spline and detour checks.
    if (!obstacles_present_) return;

    // 初始化：障碍 cell 距离 0；其他 cell 设为无穷
    for (int dx = -half_cells_; dx < n_cells_ - half_cells_; ++dx) {
      for (int dy = -half_cells_; dy < n_cells_ - half_cells_; ++dy) {
        const int gix = robot_gix_ + dx;
        const int giy = robot_giy_ + dy;
        const std::size_t idx = bufIdx(gix, giy);
        if (obstacle_mask_[idx]) dist_to_obstacle_[idx] = 0.0f;
      }
    }

    const float r = static_cast<float>(cell_resolution_);
    const float r_diag = r * std::sqrt(2.0f);

    auto idxFor = [this](int gix, int giy) { return bufIdx(gix, giy); };

    // forward pass
    for (int dx = -half_cells_; dx < n_cells_ - half_cells_; ++dx) {
      for (int dy = -half_cells_; dy < n_cells_ - half_cells_; ++dy) {
        const int gix = robot_gix_ + dx;
        const int giy = robot_giy_ + dy;
        float best = dist_to_obstacle_[idxFor(gix, giy)];
        // (-1,-1), (-1,0), (-1,1), (0,-1)
        const std::pair<int, int> neighbors[4] = {{-1, -1}, {-1, 0}, {-1, 1}, {0, -1}};
        for (const auto & nb : neighbors) {
          const int nx = gix + nb.first;
          const int ny = giy + nb.second;
          if (nx < robot_gix_ - half_cells_ || nx >= robot_gix_ + n_cells_ - half_cells_) continue;
          if (ny < robot_giy_ - half_cells_ || ny >= robot_giy_ + n_cells_ - half_cells_) continue;
          const float step = (nb.first != 0 && nb.second != 0) ? r_diag : r;
          const float cand = dist_to_obstacle_[idxFor(nx, ny)] + step;
          if (cand < best) best = cand;
        }
        dist_to_obstacle_[idxFor(gix, giy)] = best;
      }
    }

    // backward pass
    for (int dx = n_cells_ - half_cells_ - 1; dx >= -half_cells_; --dx) {
      for (int dy = n_cells_ - half_cells_ - 1; dy >= -half_cells_; --dy) {
        const int gix = robot_gix_ + dx;
        const int giy = robot_giy_ + dy;
        float best = dist_to_obstacle_[idxFor(gix, giy)];
        const std::pair<int, int> neighbors[4] = {{1, 1}, {1, 0}, {1, -1}, {0, 1}};
        for (const auto & nb : neighbors) {
          const int nx = gix + nb.first;
          const int ny = giy + nb.second;
          if (nx < robot_gix_ - half_cells_ || nx >= robot_gix_ + n_cells_ - half_cells_) continue;
          if (ny < robot_giy_ - half_cells_ || ny >= robot_giy_ + n_cells_ - half_cells_) continue;
          const float step = (nb.first != 0 && nb.second != 0) ? r_diag : r;
          const float cand = dist_to_obstacle_[idxFor(nx, ny)] + step;
          if (cand < best) best = cand;
        }
        dist_to_obstacle_[idxFor(gix, giy)] = best;
      }
    }
  }

  // 查询 (x,y) 处的距离场；超出窗口返回无穷大（视为远离障碍）。
  // 注意：调用者需持有 map_mutex_。
  float queryDistanceFieldWorld(double x, double y) const
  {
    int gix0 = 0, giy0 = 0;
    worldToGlobal(x, y, gix0, giy0);
    if (!insideWindow(gix0, giy0)) return std::numeric_limits<float>::infinity();
    return dist_to_obstacle_[bufIdx(gix0, giy0)];
  }

  // 高程查询（取 cell 平均高度；无数据时回退）。
  float queryElevation(double x, double y, float fallback) const
  {
    int gix = 0, giy = 0;
    worldToGlobal(x, y, gix, giy);
    if (!insideWindow(gix, giy)) return fallback;
    const ElevationCell & c = cells_[bufIdx(gix, giy)];
    if (!c.sameGlobal(gix, giy) || c.totalN() == 0) return fallback;
    return c.meanHeight();
  }

  // 贴路径用高程：障碍栅格不用其高度（避免贴到墙面/树干顶），并限制相对全局/机器人 z。
  float queryTraversibleElevation(double x, double y, float ref_z, float robot_z) const
  {
    int gix = 0, giy = 0;
    worldToGlobal(x, y, gix, giy);
    float z = ref_z;
    if (insideWindow(gix, giy)) {
      const std::size_t idx = bufIdx(gix, giy);
      const ElevationCell & c = cells_[bufIdx(gix, giy)];
      if (c.sameGlobal(gix, giy) && c.totalN() >= min_points_per_cell_ && !obstacle_mask_[idx]) {
        z = c.meanHeight();
      }
    }
    const float z_lo = static_cast<float>(robot_z + point_z_min_rel_robot_);
    const float z_hi = static_cast<float>(std::min(
      robot_z + point_z_max_rel_robot_,
      std::max(ref_z, robot_z) + max_z_deviation_from_global_));
    return static_cast<float>(clampd(z, z_lo, z_hi));
  }

  void publishPlannerStatus(const std::string & code)
  {
    // Heartbeat is deliberate: the controller stops if this publisher dies.
    last_planner_status_ = code;
    std_msgs::String msg;
    msg.data = code;
    status_pub_.publish(msg);
  }

  struct GlobalPathWindow
  {
    int nearest_idx{0};
    int target_idx{0};
    Eigen::Vector3d target{Eigen::Vector3d::Zero()};
    double segment_length_m{0.0};
  };

  // 截取全局 A* 前瞻段，供 RViz / 控制器跟踪球显示；运动由 status=waiting_obstacle 暂停。
  static nav_msgs::Path extractGlobalCorridorSegment(const nav_msgs::Path & global,
                                                     const GlobalPathWindow & win)
  {
    nav_msgs::Path seg;
    if (global.poses.empty()) return seg;
    seg.header = global.header;
    const int i0 = std::max(0, win.nearest_idx);
    const int i1 = std::min(win.target_idx, static_cast<int>(global.poses.size()) - 1);
    if (i1 <= i0) {
      seg.poses.push_back(global.poses[static_cast<std::size_t>(i0)]);
    } else {
      for (int i = i0; i <= i1; ++i) {
        seg.poses.push_back(global.poses[static_cast<std::size_t>(i)]);
      }
    }
    return seg;
  }

  void publishWaitState(const nav_msgs::Path & global,
                        const GlobalPathWindow & win,
                        const Eigen::Vector3d & robot_xyz,
                        const std::string & reason)
  {
    nav_msgs::Path corridor;corridor.header.frame_id=working_frame_;corridor.header.stamp=ros::Time::now();
    publishPlannerStatus("waiting_obstacle:"+reason);
    local_path_pub_.publish(corridor);
    ROS_WARN_THROTTLE(2.0,
      "[local_planner] waiting (%s): revoke local path (%zu poses); "
      "controller pauses via /local_planner/status.",
      reason.c_str(), corridor.poses.size());
  }

  static int findNearestOnPath(const nav_msgs::Path & global,
                               const Eigen::Vector3d & robot_xyz)
  {
    int nearest = 0;
    double nearest_sq = std::numeric_limits<double>::max();
    for (std::size_t i = 0; i < global.poses.size(); ++i) {
      const auto & p = global.poses[i].pose.position;
      const double dx = p.x - robot_xyz.x();
      const double dy = p.y - robot_xyz.y();
      const double dz=p.z-robot_xyz.z();
      const double d = dx * dx + dy * dy + dz*dz;
      if (d < nearest_sq) {
        nearest_sq = d;
        nearest = static_cast<int>(i);
      }
    }
    return nearest;
  }

  static double pathSegmentLength(const nav_msgs::Path & global, int i0, int i1)
  {
    if (global.poses.empty() || i1 <= i0) return 0.0;
    double len = 0.0;
    for (int i = i0 + 1; i <= i1; ++i) {
      const auto & a = global.poses[static_cast<std::size_t>(i - 1)].pose.position;
      const auto & b = global.poses[static_cast<std::size_t>(i)].pose.position;
      len += std::hypot(b.x - a.x, b.y - a.y);
    }
    return len;
  }

  static double distancePointToSegmentXY(double px, double py,
                                       double ax, double ay,
                                       double bx, double by)
  {
    const double abx = bx - ax;
    const double aby = by - ay;
    const double apx = px - ax;
    const double apy = py - ay;
    const double ab2 = abx * abx + aby * aby;
    if (ab2 < 1e-8) return std::hypot(apx, apy);
    double t = (apx * abx + apy * aby) / ab2;
    t = clampd(t, 0.0, 1.0);
    const double cx = ax + t * abx;
    const double cy = ay + t * aby;
    return std::hypot(px - cx, py - cy);
  }

  static double lateralDistanceToGlobalSegment(const nav_msgs::Path & global,
                                               int i0, int i1,
                                               double x, double y)
  {
    if (global.poses.empty()) return 0.0;
    i0 = std::max(0, i0);
    i1 = std::min(i1, static_cast<int>(global.poses.size()) - 1);
    if(i0>=i1) {
      const auto& p=global.poses[static_cast<std::size_t>(i1)].pose.position;
      return std::hypot(x-p.x,y-p.y);
    }
    double best = std::numeric_limits<double>::max();
    for (int i = i0; i < i1; ++i) {
      const auto & a = global.poses[static_cast<std::size_t>(i)].pose.position;
      const auto & b = global.poses[static_cast<std::size_t>(i + 1)].pose.position;
      best = std::min(best, distancePointToSegmentXY(x, y, a.x, a.y, b.x, b.y));
    }
    return best;
  }

  static double zAtClosestOnGlobalSegment(const nav_msgs::Path & global,
                                          int i0, int i1,
                                          double x, double y)
  {
    if (global.poses.empty()) return 0.0;
    i0 = std::max(0, i0);
    i1 = std::min(i1, static_cast<int>(global.poses.size()) - 1);
    double best_d = std::numeric_limits<double>::max();
    double best_z = global.poses[static_cast<std::size_t>(i0)].pose.position.z;
    for (int i = i0; i < i1; ++i) {
      const auto & a = global.poses[static_cast<std::size_t>(i)].pose.position;
      const auto & b = global.poses[static_cast<std::size_t>(i + 1)].pose.position;
      const double abx = b.x - a.x;
      const double aby = b.y - a.y;
      const double ab2 = abx * abx + aby * aby;
      double t = 0.0;
      if (ab2 > 1e-8) {
        t = clampd(((x - a.x) * abx + (y - a.y) * aby) / ab2, 0.0, 1.0);
      }
      const double cx = a.x + t * abx;
      const double cy = a.y + t * aby;
      const double d = std::hypot(x - cx, y - cy);
      if (d < best_d) {
        best_d = d;
        best_z = a.z + t * (b.z - a.z);
      }
    }
    return best_z;
  }

  static double pathArcLengthXY(const nav_msgs::Path & path)
  {
    if (path.poses.size() < 2) return 0.0;
    double len = 0.0;
    for (std::size_t i = 1; i < path.poses.size(); ++i) {
      const auto & a = path.poses[i - 1].pose.position;
      const auto & b = path.poses[i].pose.position;
      len += std::hypot(b.x - a.x, b.y - a.y);
    }
    return len;
  }

  static Eigen::Vector3d interpolateGlobalSegment(const nav_msgs::Path & global,
                                                  int i0, int i1, double t01)
  {
    t01 = clampd(t01, 0.0, 1.0);
    if (global.poses.empty()) return Eigen::Vector3d::Zero();
    if (i0 >= i1) {
      const auto & p = global.poses[static_cast<std::size_t>(i0)].pose.position;
      return Eigen::Vector3d(p.x, p.y, p.z);
    }
    const double total = pathSegmentLength(global, i0, i1);
    if (total < 1e-4) {
      const auto & p = global.poses[static_cast<std::size_t>(i0)].pose.position;
      return Eigen::Vector3d(p.x, p.y, p.z);
    }
    double target_len = t01 * total;
    double acc = 0.0;
    for (int i = i0; i < i1; ++i) {
      const auto & a = global.poses[static_cast<std::size_t>(i)].pose.position;
      const auto & b = global.poses[static_cast<std::size_t>(i + 1)].pose.position;
      const double seg = std::hypot(b.x - a.x, b.y - a.y);
      if (acc + seg >= target_len) {
        const double u = seg > 1e-6 ? (target_len - acc) / seg : 0.0;
        return Eigen::Vector3d(
          a.x + u * (b.x - a.x),
          a.y + u * (b.y - a.y),
          a.z + u * (b.z - a.z));
      }
      acc += seg;
    }
    const auto & last = global.poses[static_cast<std::size_t>(i1)].pose.position;
    return Eigen::Vector3d(last.x, last.y, last.z);
  }

  bool isGlobalSegmentBlocked(const nav_msgs::Path & global,
                              int nearest_idx, int target_idx) const
  {
    if (global.poses.empty() || target_idx <= nearest_idx) return false;
    const double seg_len = pathSegmentLength(global, nearest_idx, target_idx);
    const int n_samples = std::max(2,
      static_cast<int>(std::ceil(seg_len / std::max(0.05, segment_block_check_step_m_))) + 1);
    const double need_clear = robot_radius_ + segment_clearance_m_;
    int blocked_samples = 0;
    for (int s = 0; s <= n_samples; ++s) {
      const double t = static_cast<double>(s) / static_cast<double>(n_samples);
      const Eigen::Vector3d p = interpolateGlobalSegment(global, nearest_idx, target_idx, t);
      const float d = queryDistanceFieldWorld(p.x(), p.y());
      if (std::isfinite(d) && d < static_cast<float>(need_clear)) {
        ++blocked_samples;
      }
    }
    const double ratio = static_cast<double>(blocked_samples) /
      static_cast<double>(n_samples + 1);
    if (ratio >= segment_block_min_blocked_ratio_) {
      ROS_WARN_THROTTLE(2.0,
        "[local_planner] global lookahead blocked: %.0f%% samples within %.2fm of obstacle "
        "(threshold %.0f%%).",
        ratio * 100.0, need_clear, segment_block_min_blocked_ratio_ * 100.0);
      return true;
    }
    return false;
  }

  bool selectLocalTargetWindow(const nav_msgs::Path & global,
                               const Eigen::Vector3d & robot_xyz,
                               GlobalPathWindow & window)
  {
    if (global.poses.empty()) return false;

    window.nearest_idx = findNearestOnPath(global, robot_xyz);
    window.target_idx = window.nearest_idx;
    double acc = 0.0;
    const auto & np = global.poses[static_cast<std::size_t>(window.nearest_idx)].pose.position;
    acc = std::hypot(np.x - robot_xyz.x(), np.y - robot_xyz.y());
    for (int i = window.nearest_idx + 1; i < static_cast<int>(global.poses.size()); ++i) {
      const auto & a = global.poses[static_cast<std::size_t>(i - 1)].pose.position;
      const auto & b = global.poses[static_cast<std::size_t>(i)].pose.position;
      acc += std::hypot(b.x - a.x, b.y - a.y);
      window.target_idx = i;
      if (acc >= lookahead_distance_) break;
    }

    const auto & tp = global.poses[static_cast<std::size_t>(window.target_idx)].pose.position;
    window.target = Eigen::Vector3d(tp.x, tp.y, tp.z);
    window.segment_length_m = pathSegmentLength(global, window.nearest_idx, window.target_idx);
    return true;
  }

  struct PathValidation
  {
    bool ok{true};
    std::string reason;
    double max_lateral_m{0.0};
    double length_ratio{1.0};
    double max_z_dev_m{0.0};
    double min_clearance_m{std::numeric_limits<double>::infinity()};
  };

  PathValidation validateLocalPath(const nav_msgs::Path & local_path,
                                   const nav_msgs::Path & global,
                                   const GlobalPathWindow & window,
                                   const Eigen::Vector3d & robot_xyz) const
  {
    PathValidation v;
    if (local_path.poses.size() < 2) {
      v.ok = false;
      v.reason = "too_few_poses";
      return v;
    }

    // Sweep at half-cell spacing, including the current body and changes in
    // orientation. The old point-only test skipped the first 0.6 m entirely.
    double previous_yaw=robot_yaw_;
    for(std::size_t i=1;i<local_path.poses.size();++i) {
      const auto& a=local_path.poses[i-1].pose.position;const auto& b=local_path.poses[i].pose.position;
      const double distance=std::hypot(b.x-a.x,b.y-a.y);
      const double yaw=distance>1e-5?std::atan2(b.y-a.y,b.x-a.x):previous_yaw;
      const double turn=normalizeAngle(yaw-previous_yaw);
      const int count=std::max(1,int(std::ceil(std::max(distance/(cell_resolution_*0.5),std::abs(turn)/0.08))));
      for(int k=0;k<=count;++k) {
        const double t=double(k)/count;
        if(!footprintClear(a.x+t*(b.x-a.x),a.y+t*(b.y-a.y),previous_yaw+t*turn)) {
          v.ok=false;v.reason="swept_footprint_collision";return v;
        }
      }
      previous_yaw=yaw;
      if(i>1 && std::abs(b.z-a.z)>max_step_+std::tan(max_slope_)*distance) {
        v.ok=false;v.reason="step_or_slope";return v;
      }
    }

    // A robot returning from a detour has a lateral connection back to the
    // reference; excluding it makes the length ratio diverge near the goal.
    const auto& nearest=global.poses[static_cast<std::size_t>(window.nearest_idx)].pose.position;
    const double global_len = std::max(0.05, window.segment_length_m+
      std::hypot(robot_xyz.x()-nearest.x,robot_xyz.y()-nearest.y));
    const double local_len = pathArcLengthXY(local_path);
    v.length_ratio = local_len / global_len;
    if (v.length_ratio > max_path_length_ratio_) {
      v.ok = false;
      v.reason = "path_too_long";
      return v;
    }

    // 碰撞校验：沿局部路径采样查询距离场。距离场已基于「按机器人半径膨胀」的障碍
    // mask 生成，因此任一点的距离若小于 min_path_clearance_m_，说明该路径已贴入/穿过
    // 障碍的安全包络，判定为「绕不过去」，触发原地等待。跳过紧贴机器人的起始弧段，
    // 避免机器人自身或近距噪点造成误判。
    {
      double arc = 0.0;
      double min_clear = std::numeric_limits<double>::infinity();
      for (std::size_t i = 0; i < local_path.poses.size(); ++i) {
        if (i > 0) {
          const auto & a = local_path.poses[i - 1].pose.position;
          const auto & b = local_path.poses[i].pose.position;
          arc += std::hypot(b.x - a.x, b.y - a.y);
        }
        if (arc < path_collision_check_skip_m_) continue;
        const auto & p = local_path.poses[i].pose.position;
        const float d = queryDistanceFieldWorld(p.x, p.y);
      if (!std::isfinite(d)) continue;  // 无障碍（窗口边界另由 swept 检查）
        min_clear = std::min(min_clear, static_cast<double>(d));
      }
      v.min_clearance_m = min_clear;
      if (std::isfinite(min_clear) && min_clear < min_path_clearance_m_) {
        v.ok = false;
        v.reason = "collision";
        return v;
      }
    }

    for (const auto & ps : local_path.poses) {
      const double x = ps.pose.position.x;
      const double y = ps.pose.position.y;
      const double z = ps.pose.position.z;
      const double lat = lateralDistanceToGlobalSegment(
        global, window.nearest_idx, window.target_idx, x, y);
      v.max_lateral_m = std::max(v.max_lateral_m, lat);
      if (lat > max_lateral_corridor_m_) {
        v.ok = false;
        v.reason = "lateral_deviation";
        return v;
      }
      const double z_ref = zAtClosestOnGlobalSegment(
        global, window.nearest_idx, window.target_idx, x, y);
      const double z_dev = std::abs(z - z_ref);
      v.max_z_dev_m = std::max(v.max_z_dev_m, z_dev);
      if (z_dev > max_z_deviation_from_global_) {
        v.ok = false;
        v.reason = "z_deviation_global";
        return v;
      }
      if (std::abs(z - robot_xyz.z()) > max_z_deviation_from_robot_) {
        v.ok = false;
        v.reason = "z_deviation_robot";
        return v;
      }
    }
    return v;
  }

  bool footprintClear(double x,double y,double yaw) const {
    const double radius=std::hypot(body_half_length_,body_half_width_)+body_margin_+cell_resolution_;
    int gx,gy;worldToGlobal(x,y,gx,gy);
    const int cells=int(std::ceil(radius/cell_resolution_));
    const double c=std::cos(yaw),s=std::sin(yaw);
    for(int dx=-cells;dx<=cells;++dx)for(int dy=-cells;dy<=cells;++dy) {
      double wx,wy;globalToWorld(gx+dx,gy+dy,wx,wy);wx-=x;wy-=y;
      const double pad=body_margin_+cell_resolution_*0.7072;
      if(std::abs(c*wx+s*wy)>body_half_length_+pad||std::abs(-s*wx+c*wy)>body_half_width_+pad)continue;
      if(!insideWindow(gx+dx,gy+dy)||raw_obstacle_mask_[bufIdx(gx+dx,gy+dy)])return false;
      if(require_observed_detour_ && lateralDistanceToGlobalSegment(global_path_,terrain_reference_begin_,terrain_reference_end_,x+wx,y+wy)>body_half_width_+0.2) {
        const auto& support=cells_[bufIdx(gx+dx,gy+dy)];
        if(!support.sameGlobal(gx+dx,gy+dy)||support.totalN()<min_points_per_cell_)return false;
      }
    }
    return true;
  }

  // ---------------------------------------------------------------------------
  // 控制点初始化
  // ---------------------------------------------------------------------------
  void initControlPoints(const Eigen::Vector3d & robot_xyz,
                         double robot_yaw,
                         const GlobalPathWindow & path_win,
                         const nav_msgs::Path & global,
                         std::vector<Eigen::Vector3d> & ctrl_points)
  {
    const int N = n_control_points_;
    ctrl_points.assign(static_cast<std::size_t>(N), Eigen::Vector3d::Zero());
    global_ref_points_.assign(static_cast<std::size_t>(N), Eigen::Vector2d::Zero());

    ctrl_points[0] = robot_xyz;
    global_ref_points_[0] = Eigen::Vector2d(robot_xyz.x(), robot_xyz.y());

    const double pull = init_first_segment_pull_;
    Eigen::Vector3d q1 = robot_xyz;
    q1.x() += pull * std::cos(robot_yaw);
    q1.y() += pull * std::sin(robot_yaw);
    ctrl_points[1] = q1;
    global_ref_points_[1] = Eigen::Vector2d(q1.x(), q1.y());

    const Eigen::Vector3d & local_target = path_win.target;
    ctrl_points[static_cast<std::size_t>(N - 2)] = local_target;
    ctrl_points[static_cast<std::size_t>(N - 1)] = local_target;
    global_ref_points_[static_cast<std::size_t>(N - 2)] =
      Eigen::Vector2d(local_target.x(), local_target.y());
    global_ref_points_[static_cast<std::size_t>(N - 1)] = global_ref_points_[static_cast<std::size_t>(N - 2)];

    const int inner_start = 2;
    const int inner_end = N - 2;
    const int n_inner = inner_end - inner_start;
    for (int i = 0; i < n_inner; ++i) {
      const double s = static_cast<double>(i + 1) / static_cast<double>(n_inner + 1);
      Eigen::Vector3d p = interpolateGlobalSegment(
        global, path_win.nearest_idx, path_win.target_idx, s);
      ctrl_points[static_cast<std::size_t>(inner_start + i)] = p;
      global_ref_points_[static_cast<std::size_t>(inner_start + i)] =
        Eigen::Vector2d(p.x(), p.y());
    }

    const float robot_z = static_cast<float>(robot_xyz.z());
    for (int j = 0; j < N; ++j) {
      Eigen::Vector3d & p = ctrl_points[static_cast<std::size_t>(j)];
      const float ref_z = static_cast<float>(zAtClosestOnGlobalSegment(
        global, path_win.nearest_idx, path_win.target_idx, p.x(), p.y()));
      p.z() = queryTraversibleElevation(p.x(), p.y(), ref_z, robot_z);
    }
  }

  // ---------------------------------------------------------------------------
  // 优化：smoothness + collision
  //   - 调用者必须持有 map_mutex_，因为 queryElevation / queryDistanceField
  //     直接读 cells_ / dist_to_obstacle_。
  // ---------------------------------------------------------------------------
  void clampControlPointsToCorridor(std::vector<Eigen::Vector3d> & Q,
                                   int free_lo, int free_hi)
  {
    for (int i = free_lo; i < free_hi; ++i) {
      const std::size_t idx = static_cast<std::size_t>(i);
      if (idx >= global_ref_points_.size()) continue;
      const Eigen::Vector2d ref = global_ref_points_[idx];
      Eigen::Vector2d cur(Q[idx].x(), Q[idx].y());
      Eigen::Vector2d delta = cur - ref;
      const double dist = delta.norm();
      if (dist > max_lateral_corridor_m_ && dist > 1e-6) {
        cur = ref + delta * (max_lateral_corridor_m_ / dist);
        Q[idx].x() = cur.x();
        Q[idx].y() = cur.y();
      }
    }
  }

  void optimizeControlPoints(std::vector<Eigen::Vector3d> & Q,
                             const GlobalPathWindow & path_win,
                             const nav_msgs::Path & global)
  {
    const int N = static_cast<int>(Q.size());
    if (N < 4) return;

    const int free_lo = 2;
    const int free_hi = N - 2;  // exclusive: free indices = [2 .. N-2)
    if (free_hi <= free_lo) return;

    std::vector<Eigen::Vector2d> velocity(static_cast<std::size_t>(N),
      Eigen::Vector2d::Zero());
    double step = opt_step_size_;
    const float robot_z = static_cast<float>(Q[0].z());

    for (int it = 0; it < opt_max_iter_; ++it) {
      if(expired())return;
      // 计算每个 cp 的梯度（仅 x,y）
      std::vector<Eigen::Vector2d> grad(static_cast<std::size_t>(N),
        Eigen::Vector2d::Zero());

      // 1) Smoothness: r_j = Q_{j+1} - 2*Q_j + Q_{j-1}, j = 1..N-2
      //    dJ/dQ_i (i interior) = 2*(Q_{i+2} - 4 Q_{i+1} + 6 Q_i - 4 Q_{i-1} + Q_{i-2})
      //    Boundary 项按「r 外置 0」处理。
      auto rOf = [&](int j) -> Eigen::Vector2d {
        if (j < 1 || j > N - 2) return Eigen::Vector2d::Zero();
        return Eigen::Vector2d(
          Q[static_cast<std::size_t>(j + 1)].x() - 2.0 * Q[static_cast<std::size_t>(j)].x()
            + Q[static_cast<std::size_t>(j - 1)].x(),
          Q[static_cast<std::size_t>(j + 1)].y() - 2.0 * Q[static_cast<std::size_t>(j)].y()
            + Q[static_cast<std::size_t>(j - 1)].y());
      };
      for (int i = free_lo; i < free_hi; ++i) {
        Eigen::Vector2d gs =
          rOf(i - 1) - 2.0 * rOf(i) + rOf(i + 1);
        grad[static_cast<std::size_t>(i)] += 2.0 * w_smooth_ * gs;
      }

      // 2) Kinematic: 用一阶差分朝向变化代表「拐弯成本」
      //    cost_kin = sum_j ||(Q_{j+1}-Q_j) - (Q_j-Q_{j-1})||^2 = J_smooth 同构，
      //    所以单独加一份权重即可（避免和 smoothness 双权重重复）。
      //    这里直接复用 r_j 累加。
      for (int i = free_lo; i < free_hi; ++i) {
        Eigen::Vector2d gk =
          rOf(i - 1) - 2.0 * rOf(i) + rOf(i + 1);
        grad[static_cast<std::size_t>(i)] += 2.0 * w_kinematic_ * gk;
      }

      // 3) Collision: 对每个 cp 查询距离场。若 d < safe_radius，惩罚 (safe_r - d)^2，
      //    梯度方向 = 距离场的负梯度（远离障碍）。距离场梯度用中心差分估计。
      for (int i = free_lo; i < free_hi; ++i) {
        const double x = Q[static_cast<std::size_t>(i)].x();
        const double y = Q[static_cast<std::size_t>(i)].y();
        const float d = queryDistanceFieldWorld(x, y);
        if (!std::isfinite(d)) continue;
        if (d >= collision_safe_radius_m_) continue;

        const float eps = static_cast<float>(cell_resolution_);
        const float d_xp = queryDistanceFieldWorld(x + eps, y);
        const float d_xm = queryDistanceFieldWorld(x - eps, y);
        const float d_yp = queryDistanceFieldWorld(x, y + eps);
        const float d_ym = queryDistanceFieldWorld(x, y - eps);
        Eigen::Vector2d nabla_d(0.0, 0.0);
        if (std::isfinite(d_xp) && std::isfinite(d_xm)) {
          nabla_d.x() = (d_xp - d_xm) / (2.0 * eps);
        }
        if (std::isfinite(d_yp) && std::isfinite(d_ym)) {
          nabla_d.y() = (d_yp - d_ym) / (2.0 * eps);
        }
        if (nabla_d.norm() < 1e-6) {
          // 在障碍内或局部平坦：朝远离机器人的方向给一个 fallback push
          const double rx = Q[static_cast<std::size_t>(i)].x() - robot_world_x_;
          const double ry = Q[static_cast<std::size_t>(i)].y() - robot_world_y_;
          const double rn = std::hypot(rx, ry);
          if (rn > 1e-3) {
            nabla_d.x() = rx / rn;
            nabla_d.y() = ry / rn;
          } else {
            nabla_d.x() = 1.0;
          }
        }
        const double residual = static_cast<double>(collision_safe_radius_m_ - d);
        // d(cost)/d(Q) = -2 * residual * nabla_d
        Eigen::Vector2d gc = -2.0 * residual * nabla_d;
        grad[static_cast<std::size_t>(i)] += w_collision_ * gc;
      }

      // 4) 全局路径吸引：把控制点拉回 A* 走廊
      for (int i = free_lo; i < free_hi; ++i) {
        const std::size_t idx = static_cast<std::size_t>(i);
        if (idx >= global_ref_points_.size()) continue;
        const Eigen::Vector2d cur(Q[idx].x(), Q[idx].y());
        const Eigen::Vector2d & ref = global_ref_points_[idx];
        grad[idx] += 2.0 * w_global_path_ * (cur - ref);
      }

      // 5) 梯度 clip + Adam-like 动量更新
      bool any_significant = false;
      for (int i = free_lo; i < free_hi; ++i) {
        const std::size_t idx = static_cast<std::size_t>(i);
        Eigen::Vector2d & g = grad[idx];
        const double gn = g.norm();
        if (gn > opt_grad_clip_) g *= (opt_grad_clip_ / gn);
        velocity[idx] = opt_momentum_ * velocity[idx] + (1.0 - opt_momentum_) * g;
        const Eigen::Vector2d delta = -step * velocity[idx];
        Q[idx].x() += delta.x();
        Q[idx].y() += delta.y();
        if (delta.norm() > 1e-4) any_significant = true;
      }

      clampControlPointsToCorridor(Q, free_lo, free_hi);

      // 6) 每步重新贴地（z 不参与梯度，且不用障碍 cell 高度）
      for (int i = free_lo; i < free_hi; ++i) {
        Eigen::Vector3d & p = Q[static_cast<std::size_t>(i)];
        const float ref_z = static_cast<float>(zAtClosestOnGlobalSegment(
          global, path_win.nearest_idx, path_win.target_idx, p.x(), p.y()));
        p.z() = queryTraversibleElevation(p.x(), p.y(), ref_z, robot_z);
      }

      step *= opt_step_decay_;
      if (!any_significant && it > 4) break;  // 提前收敛
    }
    clampControlPointsToCorridor(Q, free_lo, free_hi);
  }

  // ---------------------------------------------------------------------------
  // B 样条采样
  // ---------------------------------------------------------------------------
  // 均匀立方 B 样条；段 i ∈ [1, N-3]，u ∈ [0,1)
  Eigen::Vector3d cubicBSpline(const std::vector<Eigen::Vector3d> & Q,
                               int seg, double u) const
  {
    const Eigen::Vector3d & q0 = Q[static_cast<std::size_t>(seg - 1)];
    const Eigen::Vector3d & q1 = Q[static_cast<std::size_t>(seg)];
    const Eigen::Vector3d & q2 = Q[static_cast<std::size_t>(seg + 1)];
    const Eigen::Vector3d & q3 = Q[static_cast<std::size_t>(seg + 2)];
    const double u2 = u * u;
    const double u3 = u2 * u;
    const double b0 = (1.0 - 3.0 * u + 3.0 * u2 - u3) / 6.0;
    const double b1 = (4.0 - 6.0 * u2 + 3.0 * u3) / 6.0;
    const double b2 = (1.0 + 3.0 * u + 3.0 * u2 - 3.0 * u3) / 6.0;
    const double b3 = u3 / 6.0;
    return b0 * q0 + b1 * q1 + b2 * q2 + b3 * q3;
  }

  nav_msgs::Path sampleBSplinePath(const std::vector<Eigen::Vector3d> & Q,
                                   double robot_z)
  {
    nav_msgs::Path path;
    path.header.stamp = ros::Time::now();
    path.header.frame_id = working_frame_;
    const int N = static_cast<int>(Q.size());
    if (N < 4) return path;

    const int seg_lo = 1;
    const int seg_hi = N - 3;  // inclusive
    const int n_segs = std::max(1, seg_hi - seg_lo + 1);
    const int samples_per_seg = std::max(2, n_spline_samples_ / n_segs);

    const float robot_zf = static_cast<float>(robot_z);
    Eigen::Vector2d prev_xy(Q[0].x(), Q[0].y());

    auto snapZ = [&](double x, double y, float ref_z, float fallback) -> double {
      if (!snap_path_z_to_terrain_) return static_cast<double>(fallback);
      return static_cast<double>(
        queryTraversibleElevation(x, y, ref_z, robot_zf)) + path_z_offset_;
    };

    // 把机器人当前位置作为第一个 pose，保证控制器追踪平滑。
    {
      geometry_msgs::PoseStamped p;
      p.header = path.header;
      p.pose.position.x = Q[0].x();
      p.pose.position.y = Q[0].y();
      p.pose.position.z = snapZ(Q[0].x(), Q[0].y(), robot_zf, robot_zf);
      p.pose.orientation.w = 1.0;
      path.poses.push_back(p);
    }

    for (int s = seg_lo; s <= seg_hi; ++s) {
      for (int k = 0; k < samples_per_seg; ++k) {
        const double u = (k + 1) / static_cast<double>(samples_per_seg);
        Eigen::Vector3d p = cubicBSpline(Q, s, u);

        const double dx = p.x() - prev_xy.x();
        const double dy = p.y() - prev_xy.y();
        const double yaw = std::atan2(dy, dx);

        const double pz_terrain = snapZ(
          p.x(), p.y(), static_cast<float>(p.z()), static_cast<float>(p.z()));

        geometry_msgs::PoseStamped ps;
        ps.header = path.header;
        ps.pose.position.x = p.x();
        ps.pose.position.y = p.y();
        ps.pose.position.z = pz_terrain;
        // yaw -> 四元数（绕 z 轴）
        tf2::Quaternion q;
        q.setRPY(0, 0, yaw);
        ps.pose.orientation.x = q.x();
        ps.pose.orientation.y = q.y();
        ps.pose.orientation.z = q.z();
        ps.pose.orientation.w = q.w();
        path.poses.push_back(ps);
        prev_xy = Eigen::Vector2d(p.x(), p.y());
      }
    }

    // 最后一个点的航向继承前一段
    if (!path.poses.empty() && path.poses.size() >= 2) {
      auto & last = path.poses.back().pose.orientation;
      const auto & second_last = path.poses[path.poses.size() - 2].pose.orientation;
      last = second_last;
    }
    return path;
  }

  // ---------------------------------------------------------------------------
  // 直接转发全局路径（fallback / 到达终点时使用）
  // ---------------------------------------------------------------------------
  void publishPath(const nav_msgs::Path & path, double robot_z = 0.0)
  {
    nav_msgs::Path out = path;
    if (out.header.frame_id.empty()) out.header.frame_id = working_frame_;
    out.header.stamp = ros::Time::now();
    local_path_pub_.publish(out);
  }

  // ---------------------------------------------------------------------------
  // 可视化
  // ---------------------------------------------------------------------------
  // 发布一帧「空」局部障碍/高程 marker，覆盖掉 latched 的旧帧。
  // 用 DELETE 动作即可让 RViz 移除，网页端 setLocalObstacleMarkers 收到空 points
  // 也会清掉红色栅格；刷新网页重新订阅时拿到的同样是空帧。
  void publishClearedLocalMarkers()
  {
    const ros::Time now = ros::Time::now();
    visualization_msgs::Marker clear;
    clear.header.stamp = now;
    clear.header.frame_id = working_frame_;
    clear.id = 0;
    clear.action = visualization_msgs::Marker::DELETE;

    if (publish_obstacle_marker_) {
      clear.ns = "local_obstacles";
      obstacle_marker_pub_.publish(clear);
    }
    if (publish_elevation_marker_) {
      clear.ns = "local_elevation";
      elevation_marker_pub_.publish(clear);
    }
  }

  void publishElevationMarkers()
  {
    if(!elevation_marker_pub_.getNumSubscribers() && !obstacle_marker_pub_.getNumSubscribers())return;
    if (!map_ready_) return;
    if (!robot_gix_inited_) return;

    // 未处于活跃导航时不再发布局部障碍栅格：清掉 latched 的旧帧后直接返回，
    // 使停止导航 + 刷新网页后地图回到「重定位后的静态占据栅格 + 实时点云」状态。
    if (!nav_active_.load()) {
      if (!local_markers_cleared_) {
        publishClearedLocalMarkers();
        local_markers_cleared_ = true;
      }
      return;
    }
    local_markers_cleared_ = false;

    visualization_msgs::Marker elev;
    elev.header.stamp = ros::Time::now();
    elev.header.frame_id = working_frame_;
    elev.ns = "local_elevation";
    elev.id = 0;
    elev.type = visualization_msgs::Marker::CUBE_LIST;
    elev.action = visualization_msgs::Marker::ADD;
    elev.pose.orientation.w = 1.0;
    elev.scale.x = cell_resolution_;
    elev.scale.y = cell_resolution_;
    elev.scale.z = cell_resolution_;

    visualization_msgs::Marker obs;
    obs.header = elev.header;
    obs.ns = "local_obstacles";
    obs.id = 0;
    obs.type = visualization_msgs::Marker::CUBE_LIST;
    obs.action = visualization_msgs::Marker::ADD;
    obs.pose.orientation.w = 1.0;
    obs.scale.x = cell_resolution_;
    obs.scale.y = cell_resolution_;
    obs.scale.z = std::max(0.05, cell_resolution_);
    obs.color.r = 1.0f;
    obs.color.g = 0.25f;
    obs.color.b = 0.15f;
    obs.color.a = 0.85f;

    float z_lo = 1e9f, z_hi = -1e9f;
    {
      std::lock_guard<std::mutex> lk(map_mutex_);
      for (int dx = -half_cells_; dx < n_cells_ - half_cells_; ++dx) {
        for (int dy = -half_cells_; dy < n_cells_ - half_cells_; ++dy) {
          const int gix = robot_gix_ + dx;
          const int giy = robot_giy_ + dy;
          const ElevationCell & c = cells_[bufIdx(gix, giy)];
          if (!c.sameGlobal(gix, giy) || c.totalN() == 0) continue;
          const float mz = c.meanHeight();
          z_lo = std::min(z_lo, mz);
          z_hi = std::max(z_hi, mz);
        }
      }
      if (!std::isfinite(z_lo) || !std::isfinite(z_hi) || z_hi <= z_lo) {
        z_lo = -1.0f; z_hi = 1.0f;
      }

      for (int dx = -half_cells_; dx < n_cells_ - half_cells_; ++dx) {
        for (int dy = -half_cells_; dy < n_cells_ - half_cells_; ++dy) {
          const int gix = robot_gix_ + dx;
          const int giy = robot_giy_ + dy;
          const ElevationCell & c = cells_[bufIdx(gix, giy)];
          if (!c.sameGlobal(gix, giy) || c.totalN() == 0) continue;
          double wx, wy;
          globalToWorld(gix, giy, wx, wy);
          const float mz = c.meanHeight();
          geometry_msgs::Point p;
          p.x = wx; p.y = wy; p.z = static_cast<double>(mz);
          elev.points.push_back(p);
          // 色阶：低 = 蓝，高 = 黄
          const float t = clampd((mz - z_lo) / (z_hi - z_lo + 1e-3f), 0.0, 1.0);
          std_msgs::ColorRGBA col;
          col.r = 0.20f + 0.75f * t;
          col.g = 0.40f + 0.45f * t;
          col.b = 0.95f - 0.65f * t;
          col.a = 0.75f;
          elev.colors.push_back(col);

          // 可视化默认只画真实（未膨胀）障碍 cell；膨胀后的安全包络仅参与
          // 规划的距离场，不再整片刷红（尤其室内狭窄环境观感极差）。
          const auto & viz_mask = visualize_inflated_obstacles_
            ? obstacle_mask_ : raw_obstacle_mask_;
          if (viz_mask[bufIdx(gix, giy)]) {
            geometry_msgs::Point op;
            op.x = wx; op.y = wy; op.z = static_cast<double>(mz) + 0.05;
            obs.points.push_back(op);
          }
        }
      }
    }

    if (publish_elevation_marker_) elevation_marker_pub_.publish(elev);
    if (publish_obstacle_marker_) obstacle_marker_pub_.publish(obs);
  }

  void publishCtrlPointsMarker(const std::vector<Eigen::Vector3d> & Q)
  {
    visualization_msgs::Marker m;
    m.header.stamp = ros::Time::now();
    m.header.frame_id = working_frame_;
    m.ns = "local_ctrl_points";
    m.id = 0;
    m.type = visualization_msgs::Marker::SPHERE_LIST;
    m.action = visualization_msgs::Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.scale.x = 0.12; m.scale.y = 0.12; m.scale.z = 0.12;
    m.color.r = 1.0f; m.color.g = 0.95f; m.color.b = 0.10f; m.color.a = 0.95f;
    for (const auto & q : Q) {
      geometry_msgs::Point p;
      p.x = q.x(); p.y = q.y(); p.z = q.z() + 0.05;
      m.points.push_back(p);
    }
    ctrl_points_marker_pub_.publish(m);
  }

  void publishLocalTargetMarker(const Eigen::Vector3d & t)
  {
    visualization_msgs::Marker m;
    m.header.stamp = ros::Time::now();
    m.header.frame_id = working_frame_;
    m.ns = "local_target";
    m.id = 0;
    m.type = visualization_msgs::Marker::SPHERE;
    m.action = visualization_msgs::Marker::ADD;
    m.pose.position.x = t.x();
    m.pose.position.y = t.y();
    m.pose.position.z = t.z() + 0.10;
    m.pose.orientation.w = 1.0;
    m.scale.x = 0.28; m.scale.y = 0.28; m.scale.z = 0.28;
    m.color.r = 1.0f; m.color.g = 0.50f; m.color.b = 0.10f; m.color.a = 1.0f;
    target_marker_pub_.publish(m);
  }

  // ---------------------------------------------------------------------------
  // 成员
  // ---------------------------------------------------------------------------
  ros::NodeHandle pnh_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  ros::Subscriber cloud_sub_, global_path_sub_, nav_status_sub_;
  ros::Publisher local_path_pub_;
  ros::Publisher elevation_marker_pub_, obstacle_marker_pub_;
  ros::Publisher ctrl_points_marker_pub_, target_marker_pub_;
  ros::Publisher status_pub_;
  ros::ServiceServer reload_params_srv_;
  ros::Timer plan_timer_, elev_publish_timer_;

  // 参数
  std::string local_cloud_topic_, global_path_topic_, local_path_topic_;
  std::string elevation_marker_topic_, obstacle_marker_topic_;
  std::string ctrl_points_marker_topic_, target_marker_topic_;
  std::string planner_status_topic_;
  std::string nav_status_topic_;
  std::string last_planner_status_;
  std::string working_frame_, base_frame_;
  std::string base_frame_candidates_csv_;
  std::vector<std::string> base_frame_candidates_;
  std::string pending_frame_token_;
  std::string active_base_frame_;
  double tf_lookup_timeout_{0.05};

  double cell_resolution_{0.10};
  double map_size_m_{10.0};
  int n_cells_{100};
  int half_cells_{50};
  double point_z_min_rel_robot_{-1.0};
  double point_z_max_rel_robot_{2.0};
  double variance_obstacle_threshold_{0.08};
  double height_diff_obstacle_threshold_{0.45};
  int min_points_per_cell_{3};
  bool obstacle_require_variance_and_height_{false};
  bool filter_isolated_obstacle_cells_{true};
  int isolated_obstacle_max_neighbors_{2};
  bool enable_obstacle_cluster_filter_{true};
  int min_obstacle_cluster_cells_{3};
  int min_obstacle_cluster_points_{25};
  double cell_decay_alpha_{0.0};
  double max_cell_age_sec_{8.0};
  double cell_refresh_sec_{3.0};
  bool visualize_inflated_obstacles_{false};
  int max_points_per_cloud_{80000};

  double robot_radius_{0.25};
  double obstacle_inflation_cells_{1};

  double lookahead_distance_{3.0};
  double min_replan_distance_{0.20};
  double goal_arrival_distance_{0.30};
  int global_path_search_radius_cells_{6};

  int n_control_points_{10};
  int n_spline_samples_{60};
  int opt_max_iter_{30};
  double opt_step_size_{0.05};
  double opt_momentum_{0.85};
  double opt_grad_clip_{2.0};
  double opt_step_decay_{1.0};
  double w_smooth_{8.0};
  double w_collision_{25.0};
  double w_kinematic_{1.0};
  double w_global_path_{18.0};
  double collision_safe_radius_m_{0.40};
  double max_curvature_{4.0};
  double init_first_segment_pull_{0.4};

  double plan_frequency_{15.0};
  double elevation_publish_frequency_{2.0};
  bool publish_elevation_marker_{true};
  bool publish_obstacle_marker_{true};
  bool publish_ctrl_points_marker_{true};
  bool publish_local_target_marker_{true};
  bool snap_path_z_to_terrain_{true};
  double path_z_offset_{0.0};

  double max_lateral_corridor_m_{1.0};
  double max_path_length_ratio_{1.45};
  double max_z_deviation_from_global_{0.45};
  double max_z_deviation_from_robot_{1.0};
  double segment_block_check_step_m_{0.25};
  double segment_clearance_m_{0.35};
  bool enable_global_segment_block_check_{false};
  double segment_block_min_blocked_ratio_{0.75};

  // 局部路径碰撞校验 + 等待迟滞
  double min_path_clearance_m_{0.05};
  double path_collision_check_skip_m_{0.30};
  int wait_enter_count_{1};
  int wait_exit_count_{4};
  int block_streak_{0};
  int clear_streak_{0};
  bool waiting_state_{false};
  nav_msgs::Path last_good_local_path_;
  bool has_last_good_local_path_{false};

  std::vector<Eigen::Vector2d> global_ref_points_;

  // 状态
  std::mutex map_mutex_;
  std::mutex path_mutex_;
  std::vector<ElevationCell> cells_;
  std::vector<uint8_t> obstacle_mask_;
  std::vector<uint8_t> raw_obstacle_mask_;
  std::vector<float> dist_to_obstacle_;
  bool obstacles_present_{false};
  int robot_gix_{0}, robot_giy_{0};
  bool robot_gix_inited_{false};
  bool map_ready_{false};
  ros::Time last_cloud_stamp_;

  nav_msgs::Path global_path_;
  bool have_global_path_{false};

  // 控制器导航状态：true=正在导航（才发布红色障碍栅格）。回调线程与 marker 发布
  // 定时器在不同线程，用 atomic 同步。local_markers_cleared_ 仅在发布定时器线程
  // 内访问，用于保证空 marker 只在「活跃→空闲」转变时清空一次。
  std::atomic<bool> nav_active_{false};
  bool local_markers_cleared_{false};

  double robot_world_x_{0.0}, robot_world_y_{0.0};
  double robot_yaw_{0},cloud_timeout_{0.5},pose_timeout_{0.3},plan_budget_ms_{65};
  double body_half_length_{0.6},body_half_width_{0.45},body_margin_{0.05};
  double max_step_{0.075},max_slope_{0.30},cloud_ms_{0};
  int detour_max_expansions_{6000},expanded_{0};bool require_observed_detour_{true};
  int terrain_reference_begin_{0},terrain_reference_end_{0};
  double no_progress_timeout_{12},progress_yaw_{0};bool stalled_{false},progress_initialized_{false};
  Eigen::Vector3d progress_pose_;ros::WallTime progress_wall_;
  std::size_t input_points_{0},sampled_points_{0};
  ros::WallTime plan_started_,last_cloud_wall_;
  ros::Publisher diagnostics_pub_;
};

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "geonav3d_local_planner");
  GeoNav3DLocalPlanner planner;
  // Bounded callbacks, one owner of map/path/status; no concurrent publication
  // of an older plan after a cancellation or fresh obstacle update.
  ros::spin();
  return 0;
}
