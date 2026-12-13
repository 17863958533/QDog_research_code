#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <queue>
#include <sstream>
#include <iomanip>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>
#include <boost/property_tree/json_parser.hpp>

#include <ros/ros.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <nav_msgs/Path.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <std_srvs/Trigger.h>
#include <visualization_msgs/Marker.h>
#include <octomap/OcTree.h>
#include <octomap_msgs/Octomap.h>
#include <octomap_msgs/conversions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <fast3d_msgs/ExportNavigationSnapshot.h>
#include <fast3d_msgs/GetNavigationMapMeta.h>
#include <fast3d_msgs/PlanSegment.h>
#include <fast3d_msgs/PatrolStatus.h>
#include <fast3d_msgs/StartPatrol.h>
#include <fast3d_planner/connected_endpoint.hpp>
#include <fast3d_planner/terrain_clearance.hpp>
#include <fast3d_planner/route_height.hpp>
#include <fast3d_planner/patrol_progress.hpp>
#include <fast3d_planner/multilevel.hpp>
#include <stdexcept>

namespace
{
struct GridIndex
{
  int x;
  int y;
  int z;

  bool operator==(const GridIndex & other) const
  {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct GridIndexHash
{
  // Identity hashes of nearby grid indices collide, and a spatial set then
  // degrades into long chains. These odd multipliers keep neighboring cells apart.
  std::size_t operator()(const GridIndex & k) const
  {
    std::size_t h = static_cast<std::uint32_t>(k.x) * 73856093u;
    h ^= static_cast<std::uint32_t>(k.y) * 19349663u;
    h ^= static_cast<std::uint32_t>(k.z) * 83492791u;
    return h;
  }
};

struct QueueNode
{
  GridIndex idx;
  double f;
  double g;
};

struct QueueNodeCompare
{
  bool operator()(const QueueNode & a, const QueueNode & b) const
  {
    return a.f > b.f;
  }
};

double euclidean(const GridIndex & a, const GridIndex & b)
{
  const double dx = static_cast<double>(a.x - b.x);
  const double dy = static_cast<double>(a.y - b.y);
  const double dz = static_cast<double>(a.z - b.z);
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

std::uint64_t hashOctomapData(const std::vector<int8_t> & data)
{
  std::uint64_t h = 1469598103934665603ULL;
  for (const auto v : data) {
    h ^= static_cast<std::uint8_t>(v);
    h *= 1099511628211ULL;
  }
  return h;
}
}  // namespace

class Fast3DPathNode
{
public:
  Fast3DPathNode()
  : nh_("~"),
    map_ready_(false),
    has_start_(false),
    has_goal_(false),
    has_goal_pose_(false),
    have_path_(false),
    planning_in_progress_(false),
    plan_seq_(0),
    last_octomap_hash_(0),
    tf_listener_(tf_buffer_)
  {
    std::string octomap_topic, start_topic, goal_topic, goal_pose_topic;
    std::string path_topic, path_marker_topic, preblocked_marker_topic;
    std::string external_preblocked_marker_topic, edited_occupied_marker_topic;
    std::string no_entry_marker_topic;
    std::string traversable_marker_topic, risk_cost_topic;

    nh_.param<std::string>("octomap_topic", octomap_topic, "/octomap");
    std::string initialpose_topic;
    nh_.param<std::string>("start_topic", start_topic, "/start_point");
    nh_.param<std::string>("goal_topic", goal_topic, "/goal_point");
    nh_.param<std::string>("goal_pose_topic", goal_pose_topic, "/goal_pose");
    nh_.param<std::string>("initialpose_topic", initialpose_topic, "/initialpose");
    nh_.param<std::string>("path_topic", path_topic, "/planned_path");
    nh_.param<std::string>("path_marker_topic", path_marker_topic, "/planned_path_marker");
    std::string stop_navigation_topic;
    nh_.param<std::string>("stop_navigation_topic", stop_navigation_topic, "/stop_navigation");
    std::string odom_topic;
    nh_.param<std::string>("odom_topic", odom_topic, "/qdog/odom");
    nh_.param<std::string>("preblocked_marker_topic", preblocked_marker_topic, "/preblocked_cells_markers");
    nh_.param<std::string>("external_preblocked_marker_topic", external_preblocked_marker_topic, "/edited_preblocked_cells_markers");
    // 禁行区（no-entry）专用通道：与地图编辑的 external_preblocked 隔离，
    // 由网页控制台在导航期间发布 latched CUBE_LIST marker。
    nh_.param<std::string>("no_entry_marker_topic", no_entry_marker_topic, "/no_entry_zones");
    nh_.param<std::string>("edited_occupied_marker_topic", edited_occupied_marker_topic, "/edited_occupied_markers");
    nh_.param<std::string>("traversable_marker_topic", traversable_marker_topic, "/traversable_cells_markers");
    nh_.param<std::string>("risk_cost_topic", risk_cost_topic, "/risk_cost_cells");
    nh_.param<std::string>("frame_id", frame_id_, "map");
    nh_.param<double>("robot_radius", robot_radius_, 0.20);
    nh_.param<int>("max_iterations", max_iterations_, 250000);
    nh_.param<double>("planning_budget_ms", planning_budget_ms_, 1500.0);
    nh_.param<int>("max_search_cells", max_search_cells_, 150000);
    nh_.param<int>("snap_search_radius_cells", snap_search_radius_cells_, 8);
    nh_.param<bool>("connected_endpoint_fallback", connected_endpoint_fallback_, false);
    nh_.param<bool>("terrain_body_clearance", terrain_body_clearance_, false);
    nh_.param<double>("terrain_body_radius", terrain_body_radius_, 0.36);
    nh_.param<double>("terrain_body_height", terrain_body_height_, 1.25);
    nh_.param<double>("terrain_body_min_height", terrain_body_min_height_, 0.0);
    nh_.param<double>("auto_start_z_offset", auto_start_z_offset_, 0.0);
    nh_.param<bool>("publish_support_surface", publish_support_surface_, false);
    nh_.param<bool>("require_ground_support", require_ground_support_, true);
    nh_.param<bool>("strict_direct_ground_support", strict_direct_ground_support_, true);
    nh_.param<int>("ground_support_xy_radius_cells", ground_support_xy_radius_cells_, 1);
    nh_.param<int>("ground_support_depth_cells", ground_support_depth_cells_, 2);
    nh_.param<int>("ground_gap_cells", ground_gap_cells_, 0);
    nh_.param<double>("support_min_ratio", support_min_ratio_, 0.50);
    nh_.param<double>("max_step", max_step_, 0.12);
    nh_.param<double>("max_slope", max_slope_, 0.45);
    nh_.param<double>("terrain_cost_weight", terrain_cost_weight_, 0.25);
    nh_.param<bool>("multilevel_search", multilevel_search_, false);
    nh_.param<double>("support_edge_weight", support_edge_weight_, 6.0);
    nh_.param<double>("support_margin_m", support_margin_m_, 0.56);
    if (multilevel_search_ &&
        (!std::isfinite(support_edge_weight_) || support_edge_weight_ < 0 ||
         !std::isfinite(support_margin_m_) || support_margin_m_ <= 0 ||
         support_margin_m_ > 1.60 || snap_search_radius_cells_ < 0 ||
         snap_search_radius_cells_ > 100))
      throw std::invalid_argument("Invalid multilevel cost or snap radius");
    nh_.param<bool>("enable_terrain_edge_check", enable_terrain_edge_check_, true);
    nh_.param<bool>("enable_preblocked_costmap", enable_preblocked_costmap_, true);
    nh_.param<bool>("enable_preprocess_mask", enable_preprocess_mask_, true);
    nh_.param<int>("preblocked_costmap_radius_cells", preblocked_costmap_radius_cells_, 3);
    nh_.param<double>("preblocked_costmap_weight", preblocked_costmap_weight_, 1.5);
    nh_.param<bool>("lowest_traversable_only", lowest_traversable_only_, false);
    nh_.param<std::string>("map_id", map_id_, "navigation_map");
    nh_.param<std::string>("source_world_file", source_world_file_, "");
    nh_.param<bool>("auto_start_from_tf", auto_start_from_tf_, true);
    nh_.param<std::string>("base_frame", base_frame_, "base_link");
    nh_.param<std::string>("base_frame_candidates", base_frame_candidates_,
                           std::string("base_link,base_footprint,aft_mapped"));
    nh_.param<double>("tf_lookup_timeout", tf_lookup_timeout_, 0.20);
    // When true, every waypoint's z (in BOTH the LINE_STRIP marker and the
    // nav_msgs/Path message) is dropped to the lowest traversable cell in
    // its (x,y) column. This keeps the cyan visualization, the lookahead
    // sphere (which uses pose.z from nav_msgs/Path) and the robot's actual
    // base_link z all on the same horizontal plane the robot drives on.
    nh_.param<bool>("project_path_to_ground", project_path_to_ground_, true);
    // Back-compat: the old flag still controls the marker-only behaviour if
    // explicitly set to false. New code paths use project_path_to_ground_.
    nh_.param<bool>("project_path_marker_to_ground", project_path_marker_to_ground_, true);

    ros::NodeHandle gnh;
    octomap_sub_ = gnh.subscribe(octomap_topic, 1, &Fast3DPathNode::onOctomap, this);
    start_sub_ = gnh.subscribe(start_topic, 1, &Fast3DPathNode::onStart, this);
    goal_sub_ = gnh.subscribe(goal_topic, 1, &Fast3DPathNode::onGoal, this);
    goal_pose_sub_ = gnh.subscribe(goal_pose_topic, 1, &Fast3DPathNode::onGoalPose, this);
    initialpose_sub_ = gnh.subscribe(initialpose_topic, 1, &Fast3DPathNode::onInitialPose, this);
    stop_navigation_sub_ = gnh.subscribe(stop_navigation_topic, 2, &Fast3DPathNode::onStopNavigation, this);
    patrol_odom_sub_ = gnh.subscribe(odom_topic, 1, &Fast3DPathNode::onPatrolOdom, this);
    patrol_board_sub_ = gnh.subscribe("/robot/status", 1, &Fast3DPathNode::onPatrolBoard, this);
    goal_reached_sub_ = gnh.subscribe("/navigation/goal_reached", 1, &Fast3DPathNode::onGoalReached, this);
    external_preblocked_sub_ = gnh.subscribe(external_preblocked_marker_topic, 1, &Fast3DPathNode::onExternalPreblockedMarker, this);
    no_entry_sub_ = gnh.subscribe(no_entry_marker_topic, 1, &Fast3DPathNode::onNoEntryMarker, this);
    edited_occupied_sub_ = gnh.subscribe(edited_occupied_marker_topic, 1, &Fast3DPathNode::onEditedOccupiedMarker, this);

    path_pub_ = gnh.advertise<nav_msgs::Path>(path_topic, 1, true);
    patrol_status_pub_ = gnh.advertise<fast3d_msgs::PatrolStatus>("/fast3d/patrol_status", 1, true);
    patrol_timer_ = gnh.createWallTimer(ros::WallDuration(0.10), &Fast3DPathNode::patrolTick, this);
    status_pub_ = gnh.advertise<std_msgs::String>("/fast3d/status", 1, true);
    status_timer_ = gnh.createWallTimer(ros::WallDuration(1.0), &Fast3DPathNode::statusHeartbeat, this);
    publishStatus();
    path_marker_pub_ = gnh.advertise<visualization_msgs::Marker>(path_marker_topic, 1, true);
    octomap_pub_ = gnh.advertise<octomap_msgs::Octomap>(octomap_topic, 1, true);
    preblocked_marker_pub_ = gnh.advertise<visualization_msgs::Marker>(preblocked_marker_topic, 1, true);
    traversable_marker_pub_ = gnh.advertise<visualization_msgs::Marker>(traversable_marker_topic, 1, true);
    risk_cost_pub_ = gnh.advertise<sensor_msgs::PointCloud2>(risk_cost_topic, 1, true);

    get_meta_srv_ = nh_.advertiseService("get_meta", &Fast3DPathNode::handleGetMapMeta, this);
    export_snapshot_srv_ = nh_.advertiseService("export_snapshot", &Fast3DPathNode::handleExportSnapshot, this);
    reload_params_srv_ = nh_.advertiseService(
      "reload_params", &Fast3DPathNode::handleReloadParams, this);
    plan_segment_srv_ = nh_.advertiseService(
      "plan_segment", &Fast3DPathNode::handlePlanSegment, this);
    start_patrol_srv_ = nh_.advertiseService("start_patrol", &Fast3DPathNode::handleStartPatrol, this);

    ROS_INFO("fast3d_path_node started. octomap=%s start=%s goal=%s path=%s",
      octomap_topic.c_str(), start_topic.c_str(), goal_topic.c_str(), path_topic.c_str());
  }

private:
  // A compact, latched status channel. Consumers must use its arrival age:
  // a latched message alone does not prove this process is still alive.
  void publishStatus()
  {
    std::ostringstream out;
    out << std::setprecision(17) << std::boolalpha
        << "{\"phase\":\"" << status_phase_ << "\",\"reason\":\"" << status_reason_
        << "\",\"goal_id\":" << goal_point_.header.seq
        << ",\"goal_stamp\":" << goal_point_.header.stamp.toSec()
        << ",\"goal\":[" << goal_point_.point.x << "," << goal_point_.point.y << "," << goal_point_.point.z
        << "],\"map_ready\":" << map_ready_ << ",\"have_start\":" << has_start_
        << ",\"have_goal\":" << has_goal_ << ",\"have_path\":" << have_path_
        << ",\"sequence\":" << plan_seq_ << ",\"path_sequence\":" << status_path_sequence_
        << ",\"iterations\":" << status_iterations_
        << ",\"path_points\":" << status_path_points_ << ",\"duration_ms\":" << status_duration_ms_
        << ",\"path_stamp\":" << status_path_stamp_
        << ",\"path_z_semantics\":\"" << (publish_support_surface_?"support_surface":"standing_cell") << "\""
        << ",\"map_resolution\":" << (octree_?octree_->getResolution():0.0)
        << ",\"auto_start_z_offset\":" << auto_start_z_offset_
        << ",\"terrain_body_min_height\":" << terrain_body_min_height_
        << ",\"start_source\":\"" << start_source_ << "\",\"start\":["
        << start_point_.point.x << "," << start_point_.point.y << "," << start_point_.point.z << "]"
        << ",\"path_end\":[" << status_path_end_.x << "," << status_path_end_.y << "," << status_path_end_.z << "]}";
    std_msgs::String msg; msg.data = out.str(); status_pub_.publish(msg);
  }

  void statusHeartbeat(const ros::WallTimerEvent &)
  {
    if (!has_goal_ && status_phase_ != "cancelled" && status_phase_ != "arrived") {
      if (auto_start_from_tf_ && map_ready_) refreshStartFromTf();
      status_phase_ = !map_ready_ ? "waiting_map" : (!has_start_ ? "waiting_start" : "ready");
    }
    publishStatus();
  }

  bool handleReloadParams(std_srvs::Trigger::Request & /*req*/,
                          std_srvs::Trigger::Response & res)
  {
    // Only parameters that do not change the map representation are reloadable.
    // Resolution/voxel geometry stays launch-time-only so a live robot cannot
    // accidentally invalidate the current map while it is driving.
    const double old_robot_radius = robot_radius_;
    const int old_max_iterations = max_iterations_;
    const double old_planning_budget_ms = planning_budget_ms_;
    const int old_max_search_cells = max_search_cells_;
    const int old_snap_search_radius_cells = snap_search_radius_cells_;
    const bool old_require_ground_support = require_ground_support_;
    const bool old_strict_direct_ground_support = strict_direct_ground_support_;
    const int old_ground_support_xy_radius_cells = ground_support_xy_radius_cells_;
    const int old_ground_support_depth_cells = ground_support_depth_cells_;
    const double old_support_min_ratio = support_min_ratio_;
    const double old_max_step = max_step_;
    const double old_max_slope = max_slope_;
    const double old_terrain_cost_weight = terrain_cost_weight_;
    const bool old_enable_terrain_edge_check = enable_terrain_edge_check_;
    const bool old_enable_preblocked_costmap = enable_preblocked_costmap_;
    const int old_preblocked_costmap_radius_cells = preblocked_costmap_radius_cells_;
    const double old_preblocked_costmap_weight = preblocked_costmap_weight_;
    const std::string old_frame_id = frame_id_;
    const std::string old_base_frame = base_frame_;
    const std::string old_base_frame_candidates = base_frame_candidates_;
    const double old_tf_lookup_timeout = tf_lookup_timeout_;

    nh_.param<double>("robot_radius", robot_radius_, robot_radius_);
    nh_.param<int>("max_iterations", max_iterations_, max_iterations_);
    nh_.param<double>("planning_budget_ms", planning_budget_ms_, planning_budget_ms_);
    nh_.param<int>("max_search_cells", max_search_cells_, max_search_cells_);
    nh_.param<int>("snap_search_radius_cells", snap_search_radius_cells_, snap_search_radius_cells_);
    nh_.param<bool>("require_ground_support", require_ground_support_, require_ground_support_);
    nh_.param<bool>("strict_direct_ground_support", strict_direct_ground_support_, strict_direct_ground_support_);
    nh_.param<int>("ground_support_xy_radius_cells", ground_support_xy_radius_cells_, ground_support_xy_radius_cells_);
    nh_.param<int>("ground_support_depth_cells", ground_support_depth_cells_, ground_support_depth_cells_);
    nh_.param<int>("ground_gap_cells", ground_gap_cells_, ground_gap_cells_);
    nh_.param<double>("support_min_ratio", support_min_ratio_, support_min_ratio_);
    nh_.param<double>("max_step", max_step_, max_step_);
    nh_.param<double>("max_slope", max_slope_, max_slope_);
    nh_.param<double>("terrain_cost_weight", terrain_cost_weight_, terrain_cost_weight_);
    nh_.param<bool>("enable_terrain_edge_check", enable_terrain_edge_check_, enable_terrain_edge_check_);
    nh_.param<bool>("enable_preblocked_costmap", enable_preblocked_costmap_, enable_preblocked_costmap_);
    nh_.param<int>("preblocked_costmap_radius_cells", preblocked_costmap_radius_cells_, preblocked_costmap_radius_cells_);
    nh_.param<double>("preblocked_costmap_weight", preblocked_costmap_weight_, preblocked_costmap_weight_);
    nh_.param<std::string>("frame_id", frame_id_, frame_id_);
    nh_.param<std::string>("base_frame", base_frame_, base_frame_);
    nh_.param<std::string>("base_frame_candidates", base_frame_candidates_, base_frame_candidates_);
    nh_.param<double>("tf_lookup_timeout", tf_lookup_timeout_, tf_lookup_timeout_);

    const bool valid =
      std::isfinite(robot_radius_) && robot_radius_ > 0.05 && robot_radius_ < 1.0 &&
      max_iterations_ > 0 && max_iterations_ <= 500000 &&
      std::isfinite(planning_budget_ms_) && planning_budget_ms_ >= 10.0 && planning_budget_ms_ <= 3000.0 &&
      max_search_cells_ > 0 && max_search_cells_ <= 300000 &&
      snap_search_radius_cells_ >= 0 && snap_search_radius_cells_ <= 100 &&
      ground_support_xy_radius_cells_ >= 0 && ground_support_xy_radius_cells_ <= 20 &&
      ground_support_depth_cells_ >= 0 && ground_support_depth_cells_ <= 20 &&
      std::isfinite(support_min_ratio_) && support_min_ratio_ >= 0.0 && support_min_ratio_ <= 1.0 &&
      std::isfinite(max_step_) && max_step_ > 0.0 && max_step_ <= 2.0 &&
      std::isfinite(max_slope_) && max_slope_ >= 0.0 && max_slope_ <= 3.0 &&
      std::isfinite(terrain_cost_weight_) && terrain_cost_weight_ >= 0.0 &&
      preblocked_costmap_radius_cells_ >= 0 && preblocked_costmap_radius_cells_ <= 100 &&
      std::isfinite(preblocked_costmap_weight_) && preblocked_costmap_weight_ >= 0.0 &&
      std::isfinite(tf_lookup_timeout_) && tf_lookup_timeout_ > 0.0 && tf_lookup_timeout_ <= 2.0 &&
      !frame_id_.empty() && !base_frame_.empty();
    if (!valid) {
      robot_radius_ = old_robot_radius;
      max_iterations_ = old_max_iterations;
      planning_budget_ms_ = old_planning_budget_ms;
      max_search_cells_ = old_max_search_cells;
      snap_search_radius_cells_ = old_snap_search_radius_cells;
      require_ground_support_ = old_require_ground_support;
      strict_direct_ground_support_ = old_strict_direct_ground_support;
      ground_support_xy_radius_cells_ = old_ground_support_xy_radius_cells;
      ground_support_depth_cells_ = old_ground_support_depth_cells;
      support_min_ratio_ = old_support_min_ratio;
      max_step_ = old_max_step;
      max_slope_ = old_max_slope;
      terrain_cost_weight_ = old_terrain_cost_weight;
      enable_terrain_edge_check_ = old_enable_terrain_edge_check;
      enable_preblocked_costmap_ = old_enable_preblocked_costmap;
      preblocked_costmap_radius_cells_ = old_preblocked_costmap_radius_cells;
      preblocked_costmap_weight_ = old_preblocked_costmap_weight;
      frame_id_ = old_frame_id;
      base_frame_ = old_base_frame;
      base_frame_candidates_ = old_base_frame_candidates;
      tf_lookup_timeout_ = old_tf_lookup_timeout;
      res.success = false;
      res.message = "rejected unsafe planner parameters; previous values remain active";
      ROS_ERROR("[path] rejected live parameter reload due to invalid safety/resource values");
      return true;
    }

    if (map_ready_)
      refreshMapLayers();
    res.success = true;
    res.message = map_ready_ ? "parameters reloaded and map layers rebuilt" :
      "parameters reloaded; waiting for octomap";
    ROS_WARN("[path] live parameters reloaded: budget=%.0fms step=%.3fm slope=%.3f support=%.2f",
      planning_budget_ms_, max_step_, max_slope_, support_min_ratio_);
    return true;
  }

  void fillBounds(geometry_msgs::Point & min_bound, geometry_msgs::Point & max_bound) const
  {
    if (!octree_) return;
    double min_x, min_y, min_z, max_x, max_y, max_z;
    octree_->getMetricMin(min_x, min_y, min_z);
    octree_->getMetricMax(max_x, max_y, max_z);
    min_bound.x = min_x; min_bound.y = min_y; min_bound.z = min_z;
    max_bound.x = max_x; max_bound.y = max_y; max_bound.z = max_z;
  }

  bool handleGetMapMeta(fast3d_msgs::GetNavigationMapMeta::Request & /*req*/,
                        fast3d_msgs::GetNavigationMapMeta::Response & res)
  {
    res.success = map_ready_ && static_cast<bool>(octree_);
    res.message = res.success ? "ok" : "octomap not ready";
    res.map_id = map_id_;
    res.frame_id = frame_id_;
    res.resolution = octree_ ? octree_->getResolution() : 0.0;
    fillBounds(res.min_bound, res.max_bound);
    res.robot_radius = robot_radius_;
    res.snap_search_radius_cells = snap_search_radius_cells_;
    res.require_ground_support = require_ground_support_;
    res.strict_direct_ground_support = strict_direct_ground_support_;
    res.ground_support_xy_radius_cells = ground_support_xy_radius_cells_;
    res.ground_support_depth_cells = ground_support_depth_cells_;
    res.enable_preblocked_costmap = enable_preblocked_costmap_;
    res.preblocked_costmap_radius_cells = preblocked_costmap_radius_cells_;
    res.preblocked_costmap_weight = preblocked_costmap_weight_;
    res.source_world_file = source_world_file_;
    return true;
  }

  bool handleExportSnapshot(fast3d_msgs::ExportNavigationSnapshot::Request & req,
                            fast3d_msgs::ExportNavigationSnapshot::Response & res)
  {
    if (!map_ready_ || !octree_) {
      res.success = false;
      res.message = "octomap not ready";
      res.snapshot_stamp = ros::Time::now();
      return true;
    }
    if (req.recompute_layers) {
      refreshMapLayers();
    } else {
      publishPreblockedCellsMarker();
      publishCellSetMarker(traversable_cells_, traversable_marker_pub_, "traversable_cells", 0.20F, 0.95F, 0.55F, 0.55F);
      publishRiskCostCloud();
    }
    res.success = true;
    res.message = "snapshot ready";
    res.snapshot_stamp = ros::Time::now();
    return true;
  }

  void onOctomap(const octomap_msgs::Octomap::ConstPtr & msg)
  {
    const std::uint64_t map_hash = hashOctomapData(msg->data);
    if (map_ready_ && map_hash == last_octomap_hash_) return;

    octree_.reset(dynamic_cast<octomap::OcTree *>(octomap_msgs::msgToMap(*msg)));
    if (!octree_) {
      ROS_ERROR("Failed to convert OctoMap message to OcTree.");
      return;
    }
    map_ready_ = true;
    last_octomap_hash_ = map_hash;
    layers_dirty_ = true;
    if (octree_) {
      octree_->getMetricMin(bounds_min_[0], bounds_min_[1], bounds_min_[2]);
      octree_->getMetricMax(bounds_max_[0], bounds_max_[1], bounds_max_[2]);
      bounds_ready_ = true;
    }
    // Decoding the scan must not rebuild the traversable set. That rebuild
    // blocks this thread, and a goal published while it runs is not read.
    // The set is built on the next plan instead. A route already being
    // tracked is left alone so the local planner is not reset on every scan.
    if (has_goal_ && auto_start_from_tf_ && !has_start_) refreshStartFromTf();
    if (has_start_ && has_goal_ && (!have_path_ || status_phase_ == "waiting_map" || status_phase_ == "waiting_start"))
      tryPlan(false);
  }

  void onEditedOccupiedMarker(const visualization_msgs::Marker::ConstPtr & msg)
  {
    if (msg->type != visualization_msgs::Marker::CUBE_LIST) {
      ROS_WARN("Ignored edited occupied marker because it is not CUBE_LIST.");
      return;
    }
    const double resolution = markerResolution(*msg);
    if (resolution <= 0.0) {
      ROS_WARN("Ignored edited occupied marker because scale is invalid.");
      return;
    }
    auto edited_tree = std::make_shared<octomap::OcTree>(resolution);
    for (const auto & point : msg->points) {
      edited_tree->updateNode(octomap::point3d(
        static_cast<float>(point.x), static_cast<float>(point.y), static_cast<float>(point.z)), true);
    }
    edited_tree->updateInnerOccupancy();
    octree_ = edited_tree;
    map_ready_ = true;
    last_octomap_hash_ = 0;
    if (!msg->header.frame_id.empty()) frame_id_ = msg->header.frame_id;
    publishCurrentOctomap();
    refreshMapLayers();
    ROS_INFO("Edited occupied marker applied. occupied_cells=%zu resolution=%.3f",
      msg->points.size(), resolution);
    if (has_start_ && has_goal_) {
      if (!planAndPublish()) ROS_WARN("No path found after edited occupied map refresh.");
    }
  }

  static double markerResolution(const visualization_msgs::Marker & msg)
  {
    const double sx = msg.scale.x > 0.0 ? msg.scale.x : 0.0;
    const double sy = msg.scale.y > 0.0 ? msg.scale.y : 0.0;
    const double sz = msg.scale.z > 0.0 ? msg.scale.z : 0.0;
    if (sx <= 0.0 && sy <= 0.0 && sz <= 0.0) return 0.0;
    if (sx > 0.0) return sx;
    if (sy > 0.0) return sy;
    return sz;
  }

  void publishCurrentOctomap()
  {
    if (!octree_) return;
    octomap_msgs::Octomap msg;
    msg.header.stamp = ros::Time::now();
    msg.header.frame_id = frame_id_;
    if (!octomap_msgs::fullMapToMsg(*octree_, msg)) {
      ROS_WARN("Failed to publish edited OctoMap message.");
      return;
    }
    octomap_pub_.publish(msg);
  }

  // Try to find the live robot position via TF in `map_frame`. Iterates
  // through candidate base frames so a customised URDF still works.
  bool lookupRobotPositionInMap(geometry_msgs::PointStamped & out) const
  {
    std::vector<std::string> candidates;
    candidates.push_back(base_frame_);
    std::string token;
    std::stringstream ss(base_frame_candidates_);
    while (std::getline(ss, token, ',')) {
      const auto trim_begin = token.find_first_not_of(" \t");
      const auto trim_end = token.find_last_not_of(" \t");
      if (trim_begin == std::string::npos) continue;
      token = token.substr(trim_begin, trim_end - trim_begin + 1);
      if (!token.empty() && std::find(candidates.begin(), candidates.end(), token) == candidates.end())
        candidates.push_back(token);
    }
    for (const auto & frame : candidates) {
      try {
        auto tf = tf_buffer_.lookupTransform(
          frame_id_, frame, ros::Time(0),
          ros::Duration(tf_lookup_timeout_));
        out.header.stamp = tf.header.stamp;
        out.header.frame_id = frame_id_;
        out.point.x = tf.transform.translation.x;
        out.point.y = tf.transform.translation.y;
        out.point.z = tf.transform.translation.z;
        return true;
      } catch (const tf2::TransformException &) {
        continue;
      }
    }
    return false;
  }

  // Overwrite the planning start point with the current robot pose. Called
  // every time a goal arrives so the user no longer has to set "2D Pose
  // Estimate" by hand (which used to publish z=0 and produced floating paths).
  bool refreshStartFromTf()
  {
    geometry_msgs::PointStamped robot_in_map;
    if (!lookupRobotPositionInMap(robot_in_map)) {
      ROS_WARN_THROTTLE(2.0,
        "auto_start_from_tf enabled but TF %s -> {%s,%s} unavailable; "
        "falling back to last manual start.",
        frame_id_.c_str(), base_frame_.c_str(), base_frame_candidates_.c_str());
      return false;
    }
    start_point_ = robot_in_map;
    start_point_.point.z=fast3d::standingStartFromBody(start_point_.point.z,auto_start_z_offset_);
    start_source_=auto_start_z_offset_!=0.0?"tf_body_offset":"tf_body";
    has_start_ = true;
    return true;
  }

  void onStart(const geometry_msgs::PointStamped::ConstPtr & msg)
  {
    start_point_ = *msg;
    start_source_="manual";
    has_start_ = true;
    ROS_INFO("Start set to [%.3f, %.3f, %.3f] (manual)",
             msg->point.x, msg->point.y, msg->point.z);
    tryPlan(true);
  }

  void onInitialPose(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr & msg)
  {
    start_source_="manual";
    start_point_.header = msg->header;
    start_point_.point.x = msg->pose.pose.position.x;
    start_point_.point.y = msg->pose.pose.position.y;
    start_point_.point.z = msg->pose.pose.position.z;
    has_start_ = true;
    ROS_INFO("Start (from initialpose) set to [%.3f, %.3f, %.3f]",
      start_point_.point.x, start_point_.point.y, start_point_.point.z);
    tryPlan(true);
  }

  void onGoalReached(const geometry_msgs::PoseStamped::ConstPtr & msg)
  {
    if (patrolActive()) {
      if (!msg || patrol_phase_ != "running" || patrol_path_.poses.size() < 2 ||
          msg->header.stamp < patrol_path_.header.stamp) return;
      const auto &goal = patrol_path_.poses.back().pose.position;
      const auto &reached = msg->pose.position;
      if (fast3d::distance(xy(goal), xy(reached)) <= 0.12 && std::abs(goal.z - reached.z) < 0.65)
        patrol_terminal_reached_ = true;
      return;
    }
    // A stale arrival must not erase a newer goal that was accepted afterwards.
    if (!msg || !has_goal_ || !have_path_ || status_phase_ != "path_ready" ||
        msg->header.stamp < goal_accepted_at_ || msg->header.stamp.toSec() < status_path_stamp_) return;
    const auto &reached = msg->pose.position;
    if (fast3d::distance(xy(status_path_end_), xy(reached)) > 0.12 ||
        std::abs(status_path_end_.z - reached.z) >= 0.65) return;
    has_goal_ = false;
    has_goal_pose_ = false;
    publishClearedPath();
    status_phase_ = "arrived";
    status_reason_ = "goal_reached";
    publishStatus();
    ROS_INFO("Goal reached. Cleared the latched route and waiting for the next goal.");
  }

  void onGoal(const geometry_msgs::PointStamped::ConstPtr & msg)
  {
    if (patrolActive()) return;
    if (!std::isfinite(msg->point.x) || !std::isfinite(msg->point.y) || !std::isfinite(msg->point.z)) return;
    goal_accepted_at_ = ros::Time::now();
    goal_point_ = *msg;
    has_goal_pose_ = false;
    has_goal_ = true;
    ROS_INFO("Goal set to [%.3f, %.3f, %.3f]", msg->point.x, msg->point.y, msg->point.z);
    if (auto_start_from_tf_ && refreshStartFromTf()) {
      ROS_INFO("Start refreshed from TF (robot %s in %s): [%.3f, %.3f, %.3f]",
               base_frame_.c_str(), frame_id_.c_str(),
               start_point_.point.x, start_point_.point.y, start_point_.point.z);
    }
    tryPlan(true);
  }

  void onGoalPose(const geometry_msgs::PoseStamped::ConstPtr & msg)
  {
    if (patrolActive()) return;
    if (!std::isfinite(msg->pose.position.x) || !std::isfinite(msg->pose.position.y) || !std::isfinite(msg->pose.position.z)) return;
    goal_accepted_at_ = ros::Time::now();
    goal_pose_ = *msg;
    has_goal_pose_ = true;
    goal_point_.header = msg->header;
    goal_point_.point.x = msg->pose.position.x;
    goal_point_.point.y = msg->pose.position.y;
    goal_point_.point.z = msg->pose.position.z;
    has_goal_ = true;
    const double yaw = std::atan2(
      2.0 * (msg->pose.orientation.w * msg->pose.orientation.z +
      msg->pose.orientation.x * msg->pose.orientation.y),
      1.0 - 2.0 * (msg->pose.orientation.y * msg->pose.orientation.y +
      msg->pose.orientation.z * msg->pose.orientation.z));
    ROS_INFO("Goal set to [%.3f, %.3f, %.3f] yaw=%.1f deg",
      msg->pose.position.x, msg->pose.position.y, msg->pose.position.z,
      yaw * 180.0 / M_PI);
    if (auto_start_from_tf_ && refreshStartFromTf()) {
      ROS_INFO("Start refreshed from TF (robot %s in %s): [%.3f, %.3f, %.3f]",
               base_frame_.c_str(), frame_id_.c_str(),
               start_point_.point.x, start_point_.point.y, start_point_.point.z);
    }
    tryPlan(true);
  }

  // 停止导航：清除当前目标并清空 latched 的 /planned_path 与路径 marker。
  // 不清空会导致：网页刷新 / RViz 重连后仍拿到上一次导航的旧路径残留，
  // 且局部规划器会继续对旧全局路径做优化。
  void onStopNavigation(const std_msgs::Bool::ConstPtr & msg)
  {
    if (!msg || !msg->data) return;
    if (patrolActive()) {
      if (patrol_phase_ != "stopping") finishPatrol("cancelled", "cancelled");
      return;
    }
    has_goal_ = false;
    has_goal_pose_ = false;
    publishClearedPath();
    status_phase_ = "cancelled"; status_reason_.clear();
    publishStatus();
    ROS_INFO("Stop navigation received. Goal cleared and latched planned_path emptied.");
  }

  void publishClearedPath()
  {
    have_path_ = false;
    status_path_points_ = 0;
    status_path_stamp_ = 0.0;
    status_path_sequence_ = 0;
    status_path_end_ = geometry_msgs::Point();
    nav_msgs::Path empty;
    empty.header.stamp = ros::Time::now();
    empty.header.frame_id = frame_id_;
    path_pub_.publish(empty);

    visualization_msgs::Marker m;
    m.header = empty.header;
    m.ns = "fast3d_path";
    m.id = 0;
    m.action = visualization_msgs::Marker::DELETE;
    path_marker_pub_.publish(m);
  }

  void tryPlan(bool force)
  {
    if (!has_goal_ || planning_in_progress_) return;
    if (!map_ready_ || !has_start_) {
      status_phase_ = !map_ready_ ? "waiting_map" : "waiting_start";
      status_reason_ = !map_ready_ ? "map_not_ready" : "start_tf_unavailable";
      publishStatus(); return;
    }
    const ros::WallTime now = ros::WallTime::now();
    if (!force && (now - last_plan_wall_).toSec() < 2.0) return;
    last_plan_wall_ = now;
    const bool ok = planAndPublish();
    if (!ok) {
      ROS_WARN_THROTTLE(2.0, "A* planning failed.");
    }
  }

  GridIndex worldToGrid(double x, double y, double z) const
  {
    const double r = octree_->getResolution();
    return GridIndex{static_cast<int>(std::floor(x / r)),
                     static_cast<int>(std::floor(y / r)),
                     static_cast<int>(std::floor(z / r))};
  }

  octomap::point3d gridToWorld(const GridIndex & idx) const
  {
    const double r = octree_->getResolution();
    return octomap::point3d(
      static_cast<float>((static_cast<double>(idx.x) + 0.5) * r),
      static_cast<float>((static_cast<double>(idx.y) + 0.5) * r),
      static_cast<float>((static_cast<double>(idx.z) + 0.5) * r));
  }

  bool isInsideMetricBounds(const GridIndex & idx, bool standing_layer = false) const
  {
    const auto p = gridToWorld(idx);
    const double x = p.x(), y = p.y(), z = p.z();
    const auto upperZ = [&](double map_max_z) {
      return standing_layer ? fast3d::standingUpperBound(map_max_z, octree_->getResolution()) : map_max_z;
    };
    if (bounds_ready_) {
      return x >= bounds_min_[0] && x <= bounds_max_[0] &&
             y >= bounds_min_[1] && y <= bounds_max_[1] &&
             z >= bounds_min_[2] && z <= upperZ(bounds_max_[2]);
    }
    double min_x, min_y, min_z, max_x, max_y, max_z;
    octree_->getMetricMin(min_x, min_y, min_z);
    octree_->getMetricMax(max_x, max_y, max_z);
    return x >= min_x && x <= max_x && y >= min_y && y <= max_y && z >= min_z && z <= upperZ(max_z);
  }

  bool hasGroundSupport(const GridIndex & idx, bool strict, int xy_radius, int depth) const
  {
    if (strict) {
      return isOccupiedCell(GridIndex{idx.x, idx.y, idx.z - 1});
    }
    for (int dz = 1; dz <= std::max(1, depth); ++dz) {
      for (int dx = -xy_radius; dx <= xy_radius; ++dx) {
        for (int dy = -xy_radius; dy <= xy_radius; ++dy) {
          if (isOccupiedCell(GridIndex{idx.x + dx, idx.y + dy, idx.z - dz}))
            return true;
        }
      }
    }
    return false;
  }

  // A single occupied voxel below the center is not enough evidence for a
  // quadruped footprint.  This samples the center and four footprint points,
  // but deliberately uses a ratio rather than requiring a complete surface.
  // Partial scans therefore remain usable while isolated floating cells are
  // rejected.
  bool hasFootprintSupport(const GridIndex & idx) const
  {
    if (!require_ground_support_) return true;
    const double r = octree_->getResolution();
    const int ring = std::max(1, static_cast<int>(std::round(robot_radius_ / r * 0.75)));
    const GridIndex samples[5]{
      GridIndex{idx.x, idx.y, idx.z},
      GridIndex{idx.x + ring, idx.y, idx.z},
      GridIndex{idx.x - ring, idx.y, idx.z},
      GridIndex{idx.x, idx.y + ring, idx.z},
      GridIndex{idx.x, idx.y - ring, idx.z}};
    int supported = 0;
    for (const auto & sample : samples) {
      if (hasGroundSupport(sample, strict_direct_ground_support_,
                           ground_support_xy_radius_cells_, ground_support_depth_cells_)) {
        ++supported;
      }
    }
    const double ratio = static_cast<double>(supported) / 5.0;
    return ratio + 1e-9 >= std::max(0.0, std::min(1.0, support_min_ratio_));
  }

  bool isTerrainEdgeAllowed(const GridIndex & from, const GridIndex & to) const
  {
    if (multilevel_search_ && !fast3d::multilevel::admissible(from, to,
        [this](const GridIndex& c) { return traversable_cells_.count(c) != 0; }))
      return false;
    if (!enable_terrain_edge_check_) return true;
    const double r = octree_->getResolution();
    const double horizontal = r * std::sqrt(static_cast<double>(
      (to.x - from.x) * (to.x - from.x) + (to.y - from.y) * (to.y - from.y)));
    const double vertical = r * std::abs(to.z - from.z);
    if (horizontal < 1e-6) return vertical <= max_step_;
    return vertical <= max_step_ + horizontal * std::max(0.0, max_slope_);
  }

  double terrainEdgeCost(const GridIndex & from, const GridIndex & to) const
  {
    const double r = octree_->getResolution();
    const double horizontal = r * std::sqrt(static_cast<double>(
      (to.x - from.x) * (to.x - from.x) + (to.y - from.y) * (to.y - from.y)));
    const double vertical = r * std::abs(to.z - from.z);
    if (horizontal < 1e-6) return vertical * terrain_cost_weight_;
    return terrain_cost_weight_ * vertical / std::max(horizontal, r);
  }

  bool isOccupiedCell(const GridIndex & idx) const
  {
    if (!isInsideMetricBounds(idx)) return false;
    if (occupied_index_)
      return occupied_index_->find(idx) != occupied_index_->end();
    const auto p = gridToWorld(idx);
    const octomap::OcTreeNode * node = octree_->search(p);
    return node && octree_->isNodeOccupied(node);
  }

  void collectOccupiedCells(std::unordered_set<GridIndex, GridIndexHash> & occupied) const
  {
    occupied.clear();
    if (!octree_) return;
    const double res = octree_->getResolution();
    for (auto it = octree_->begin_leafs(); it != octree_->end_leafs(); ++it) {
      if (!octree_->isNodeOccupied(*it)) continue;
      const double size = it.getSize();
      if (size <= res * 1.01) {
        occupied.insert(worldToGrid(it.getX(), it.getY(), it.getZ()));
        continue;
      }
      const int n = std::max(1, static_cast<int>(std::lround(size / res)));
      const double origin = -0.5 * size;
      for (int ix = 0; ix < n; ++ix)
        for (int iy = 0; iy < n; ++iy)
          for (int iz = 0; iz < n; ++iz) {
            occupied.insert(worldToGrid(
              it.getX() + origin + (ix + 0.5) * res,
              it.getY() + origin + (iy + 0.5) * res,
              it.getZ() + origin + (iz + 0.5) * res));
          }
    }
  }

  void refreshMapLayers()
  {
    const ros::WallTime t0 = ros::WallTime::now();
    // Const bound queries walk every leaf while the tree is marked dirty.
    // Cache them once so later occupancy tests stay O(1).
    if (octree_) {
      octree_->getMetricMin(bounds_min_[0], bounds_min_[1], bounds_min_[2]);
      octree_->getMetricMax(bounds_max_[0], bounds_max_[1], bounds_max_[2]);
      bounds_ready_ = true;
    }
    std::unordered_set<GridIndex, GridIndexHash> occupied;
    collectOccupiedCells(occupied);
    occupied_index_ = &occupied;
    rebuildPreblockedCells();
    rebuildDerivedLayers();
    rebuildPreblockedCostmap();
    occupied_index_ = nullptr;
    ROS_INFO_THROTTLE(2.0, "Map layers refreshed in %.0f ms. occupied=%zu traversable=%zu",
      (ros::WallTime::now() - t0).toSec() * 1000.0, occupied.size(), traversable_cells_.size());
  }

  bool hasNonOccupiedNeighborSameLevel(const GridIndex & idx) const
  {
    for (int dx = -1; dx <= 1; ++dx)
      for (int dy = -1; dy <= 1; ++dy) {
        if (dx == 0 && dy == 0) continue;
        const GridIndex n{idx.x + dx, idx.y + dy, idx.z};
        if (!isInsideMetricBounds(n)) continue;
        if (!isOccupiedCell(n)) return true;
      }
    return false;
  }

  bool hasSameLevelNeighborWithOccupiedAbove(const GridIndex & idx) const
  {
    for (int dx = -1; dx <= 1; ++dx)
      for (int dy = -1; dy <= 1; ++dy) {
        if (dx == 0 && dy == 0) continue;
        const GridIndex n{idx.x + dx, idx.y + dy, idx.z};
        if (!isInsideMetricBounds(n)) continue;
        const GridIndex n_above{n.x, n.y, n.z + 1};
        if (!isInsideMetricBounds(n_above)) continue;
        if (isOccupiedCell(n_above)) return true;
      }
    return false;
  }

  void rebuildPreblockedCells()
  {
    preblocked_cells_.clear();
    if (!octree_ || !enable_preprocess_mask_) return;
    std::unordered_set<GridIndex, GridIndexHash> candidates;
    for (auto it = octree_->begin_leafs(); it != octree_->end_leafs(); ++it) {
      if (!octree_->isNodeOccupied(*it)) continue;
      const GridIndex occ = worldToGrid(it.getX(), it.getY(), it.getZ());
      for (int dx = -1; dx <= 1; ++dx)
        for (int dy = -1; dy <= 1; ++dy) {
          if (dx == 0 && dy == 0) continue;
          candidates.insert(GridIndex{occ.x + dx, occ.y + dy, occ.z});
        }
    }
    for (const auto & c : candidates) {
      if (!isInsideMetricBounds(c) || isOccupiedCell(c)) continue;
      const GridIndex below0{c.x, c.y, c.z - 1};
      const bool below0_occ = isInsideMetricBounds(below0) && isOccupiedCell(below0);
      if (below0_occ && hasSameLevelNeighborWithOccupiedAbove(c)) {
        preblocked_cells_.insert(c);
        continue;
      }
      const GridIndex above1{c.x, c.y, c.z + 1};
      const bool above1_occ = isInsideMetricBounds(above1) && isOccupiedCell(above1);
      if (!hasNonOccupiedNeighborSameLevel(c) || above1_occ) continue;
      const GridIndex below1{c.x, c.y, c.z - 1};
      if (!isInsideMetricBounds(below1)) continue;
      if (!isOccupiedCell(below1)) preblocked_cells_.insert(c);
    }
    for (const auto & c : external_preblocked_cells_) {
      if (isInsideMetricBounds(c) && !isOccupiedCell(c)) preblocked_cells_.insert(c);
    }
    for (const auto & c : no_entry_cells_) {
      if (isInsideMetricBounds(c) && !isOccupiedCell(c)) preblocked_cells_.insert(c);
    }
    ROS_INFO("Preprocess mask rebuilt. preblocked_cells=%zu external=%zu no_entry=%zu",
      preblocked_cells_.size(), external_preblocked_cells_.size(), no_entry_cells_.size());
    publishPreblockedCellsMarker();
  }

  void onExternalPreblockedMarker(const visualization_msgs::Marker::ConstPtr & msg)
  {
    external_preblocked_cells_.clear();
    if (!octree_) return;
    for (const auto & point : msg->points) {
      const GridIndex idx = worldToGrid(point.x, point.y, point.z);
      if (isInsideMetricBounds(idx) && !isOccupiedCell(idx))
        external_preblocked_cells_.insert(idx);
    }
    ROS_INFO("Received external preblocked marker. cells=%zu", external_preblocked_cells_.size());
    refreshMapLayers();
    if (map_ready_ && has_start_ && has_goal_) {
      if (!planAndPublish()) ROS_WARN("No path found after external preblocked update.");
    }
  }

  // 禁行区专用回调：网页控制台发布的 CUBE_LIST marker，点即禁行体素中心。
  // 与 external_preblocked 分开存储，二者最终都并入 preblocked_cells_ 参与规划。
  void onNoEntryMarker(const visualization_msgs::Marker::ConstPtr & msg)
  {
    no_entry_cells_.clear();
    if (!octree_) return;
    for (const auto & point : msg->points) {
      const GridIndex idx = worldToGrid(point.x, point.y, point.z);
      if (isInsideMetricBounds(idx) && !isOccupiedCell(idx))
        no_entry_cells_.insert(idx);
    }
    ROS_INFO("Received no-entry marker. cells=%zu", no_entry_cells_.size());
    refreshMapLayers();
    if (map_ready_ && has_start_ && has_goal_) {
      if (!planAndPublish()) ROS_WARN("No path found after no-entry update.");
    }
  }

  void rebuildPreblockedCostmap()
  {
    preblocked_costmap_.clear();
    if (!octree_ || !enable_preblocked_costmap_) return;
    const int radius_cells = std::max(1, preblocked_costmap_radius_cells_);
    const double denom = static_cast<double>(radius_cells) + 1.0;
    for (const auto & c : preblocked_cells_) {
      for (int dx = -radius_cells; dx <= radius_cells; ++dx)
        for (int dy = -radius_cells; dy <= radius_cells; ++dy)
          for (int dz = -radius_cells; dz <= radius_cells; ++dz) {
            if (dx == 0 && dy == 0 && dz == 0) continue;
            const GridIndex n{c.x + dx, c.y + dy, c.z + dz};
            if (!isInsideMetricBounds(n)) continue;
            if (traversable_cells_.find(n) == traversable_cells_.end()) continue;
            if (preblocked_cells_.find(n) != preblocked_cells_.end()) continue;
            const double d = std::sqrt(static_cast<double>(dx*dx + dy*dy + dz*dz));
            if (d > static_cast<double>(radius_cells)) continue;
            const double cst = std::max(0.0, (denom - d) / denom);
            auto it = preblocked_costmap_.find(n);
            if (it == preblocked_costmap_.end() || cst > it->second)
              preblocked_costmap_[n] = cst;
          }
    }
    ROS_INFO("Preblocked costmap rebuilt. cells=%zu radius=%d", preblocked_costmap_.size(), radius_cells);
    publishRiskCostCloud();
  }

  double getPreblockedCost(const GridIndex & idx) const
  {
    const auto it = preblocked_costmap_.find(idx);
    return it == preblocked_costmap_.end() ? 0.0 : it->second;
  }

  void publishCellSetMarker(const std::unordered_set<GridIndex, GridIndexHash> & cells,
    const ros::Publisher & publisher, const std::string & ns,
    float r_color, float g_color, float b_color, float a_color) const
  {
    if (!octree_) return;
    visualization_msgs::Marker marker;
    marker.header.stamp = ros::Time::now();
    marker.header.frame_id = frame_id_;
    marker.ns = ns;
    marker.id = 0;
    marker.type = visualization_msgs::Marker::CUBE_LIST;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    const double resolution = octree_->getResolution();
    marker.scale.x = resolution;
    marker.scale.y = resolution;
    marker.scale.z = resolution;
    marker.color.r = r_color;
    marker.color.g = g_color;
    marker.color.b = b_color;
    marker.color.a = a_color;
    marker.points.reserve(cells.size());
    for (const auto & c : cells) {
      const auto p = gridToWorld(c);
      geometry_msgs::Point q;
      q.x = p.x(); q.y = p.y(); q.z = p.z();
      marker.points.push_back(q);
    }
    publisher.publish(marker);
  }

  void publishPreblockedCellsMarker()
  {
    publishCellSetMarker(preblocked_cells_, preblocked_marker_pub_, "preblocked_cells", 0.15F, 0.35F, 1.0F, 0.95F);
  }

  void publishRiskCostCloud() const
  {
    sensor_msgs::PointCloud2 cloud_msg;
    cloud_msg.header.stamp = ros::Time::now();
    cloud_msg.header.frame_id = frame_id_;
    sensor_msgs::PointCloud2Modifier modifier(cloud_msg);
    modifier.setPointCloud2Fields(4,
      "x", 1, sensor_msgs::PointField::FLOAT32,
      "y", 1, sensor_msgs::PointField::FLOAT32,
      "z", 1, sensor_msgs::PointField::FLOAT32,
      "intensity", 1, sensor_msgs::PointField::FLOAT32);
    modifier.resize(preblocked_costmap_.size());
    sensor_msgs::PointCloud2Iterator<float> iter_x(cloud_msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(cloud_msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(cloud_msg, "z");
    sensor_msgs::PointCloud2Iterator<float> iter_i(cloud_msg, "intensity");
    for (const auto & entry : preblocked_costmap_) {
      const auto p = gridToWorld(entry.first);
      *iter_x = p.x(); *iter_y = p.y(); *iter_z = p.z();
      *iter_i = static_cast<float>(entry.second);
      ++iter_x; ++iter_y; ++iter_z; ++iter_i;
    }
    risk_cost_pub_.publish(cloud_msg);
  }

  // Pack 2D (x,y) grid index into a single int64 hash key so the path marker
  // can quickly look up the lowest traversable Z per column for visualization.
  static std::int64_t packXY(int x, int y)
  {
    return (static_cast<std::int64_t>(static_cast<std::uint32_t>(x)) << 32) |
           static_cast<std::int64_t>(static_cast<std::uint32_t>(y));
  }

  void rebuildDerivedLayers()
  {
    traversable_cells_.clear();
    supported_cells_.clear();
    edge_penalties_.clear();
    lowest_traversable_z_per_xy_.clear();
    if (!octree_ || !occupied_index_) return;
    // Standing cells are the free voxels just above an occupied surface,
    // widened by the support radius so one missing floor cell does not split
    // the route. Support is implied by how the cells are generated, so this
    // pass does not search a neighborhood for every candidate.
    const int xy = std::max(0, ground_support_xy_radius_cells_);
    traversable_cells_.reserve(occupied_index_->size() * 2);
    std::vector<GridIndex> surfaces;
    surfaces.reserve(occupied_index_->size());
    for (const auto & occ : *occupied_index_) {
      if (occupied_index_->find(GridIndex{occ.x, occ.y, occ.z + 1}) != occupied_index_->end())
        continue;
      surfaces.push_back(GridIndex{occ.x, occ.y, occ.z + 1});
    }
    auto accept = [&](const GridIndex & idx) {
      if (occupied_index_->find(idx) != occupied_index_->end()) return;
      if (!isInsideMetricBounds(idx, true)) return;
      if (lowest_traversable_only_ && !terrain_body_clearance_) {
        const auto key = packXY(idx.x, idx.y);
        auto it = lowest_traversable_z_per_xy_.find(key);
        if (it != lowest_traversable_z_per_xy_.end() && idx.z > it->second) return;
      }
      traversable_cells_.insert(idx);
      const auto key = packXY(idx.x, idx.y);
      auto it = lowest_traversable_z_per_xy_.find(key);
      if (it == lowest_traversable_z_per_xy_.end() || idx.z < it->second)
        lowest_traversable_z_per_xy_[key] = idx.z;
    };
    for (const auto & surface : surfaces) accept(surface);
    if (xy > 0) {
      const std::vector<GridIndex> seeds(traversable_cells_.begin(), traversable_cells_.end());
      for (const auto & cell : seeds)
        for (int dx = -xy; dx <= xy; ++dx)
          for (int dy = -xy; dy <= xy; ++dy)
            accept(GridIndex{cell.x + dx, cell.y + dy, cell.z});
    }
    if (lowest_traversable_only_ && !terrain_body_clearance_) {
      for (auto it = traversable_cells_.begin(); it != traversable_cells_.end();) {
        const auto key = packXY(it->x, it->y);
        if (it->z != lowest_traversable_z_per_xy_[key]) it = traversable_cells_.erase(it);
        else ++it;
      }
    }
    if (terrain_body_clearance_) {
      const auto guard_started=ros::WallTime::now();
      fast3d::TerrainClearance<GridIndex,GridIndexHash> guard(*occupied_index_,octree_->getResolution(),
        terrain_body_radius_,terrain_body_height_,max_step_,max_slope_,terrain_body_min_height_);
      std::size_t unsupported=0,blocked=0;
      for(auto it=traversable_cells_.begin();it!=traversable_cells_.end();) {
        if(!hasFootprintSupport(*it)) {++unsupported;it=traversable_cells_.erase(it);}
        else if(!guard.clear(*it)) {++blocked;it=traversable_cells_.erase(it);}
        else ++it;
      }
      // Project display/path Z only onto surviving clearance-checked cells.
      lowest_traversable_z_per_xy_.clear();
      for(const auto &cell:traversable_cells_) {
        const auto key=packXY(cell.x,cell.y);
        auto found=lowest_traversable_z_per_xy_.find(key);
        if(found==lowest_traversable_z_per_xy_.end() || cell.z<found->second)
          lowest_traversable_z_per_xy_[key]=cell.z;
      }
      if(lowest_traversable_only_) for(auto it=traversable_cells_.begin();it!=traversable_cells_.end();) {
        if(it->z!=lowest_traversable_z_per_xy_[packXY(it->x,it->y)])it=traversable_cells_.erase(it);
        else ++it;
      }
      ROS_INFO("Terrain body guard: kept=%zu unsupported=%zu blocked=%zu planes=%zu fitted=%zu residual_rejected=%zu refresh_ms=%.1f radius=%.2f height=%.2f min_height=%.2f",
        traversable_cells_.size(),unsupported,blocked,guard.cachedPlanes(),guard.fittedPlanes(),
        guard.residualRejectedPlanes(),
        (ros::WallTime::now()-guard_started).toSec()*1000,terrain_body_radius_,terrain_body_height_,terrain_body_min_height_);
    }
    bridgeSmallGroundGaps();
    if (multilevel_search_) {
      supported_cells_ = traversable_cells_;
      lowest_traversable_z_per_xy_.clear();
      for (auto it = traversable_cells_.begin(); it != traversable_cells_.end();) {
        if (excludedEnvelope(*it)) {
          it = traversable_cells_.erase(it);
          continue;
        }
        const auto key = packXY(it->x, it->y);
        const auto entry = lowest_traversable_z_per_xy_.emplace(key, it->z);
        if (!entry.second) entry.first->second = std::min(entry.first->second, it->z);
        ++it;
      }
    }
    // A full-floor cube list is tens of megabytes and blocks this callback,
    // so goals cannot be read. The path marker is the display that matters.
    if (traversable_cells_.size() <= 20000)
      publishCellSetMarker(traversable_cells_, traversable_marker_pub_, "traversable_cells", 0.20F, 0.95F, 0.55F, 0.55F);
  }

  // Mask columns include the standing footprint and the rigid body above it.
  // They remain part of the physical support used for boundary distances.
  bool excludedEnvelope(const GridIndex& cell) const
  {
    if (preblocked_cells_.empty()) return false;
    const double h = octree_->getResolution();
    const double radius = terrain_body_clearance_ ? terrain_body_radius_ : robot_radius_;
    const int n = static_cast<int>(std::ceil(radius / h));
    const int top = terrain_body_clearance_ ?
      static_cast<int>(std::floor(terrain_body_height_ / h)) : 0;
    for (int i = -n; i <= n; ++i)
      for (int j = -n; j <= n; ++j) {
        if (h * std::hypot(i, j) > radius) continue;
        for (int k = 0; k <= top; ++k) {
          if (k > 0 && k * h < terrain_body_min_height_) continue;
          if (preblocked_cells_.count(GridIndex{cell.x + i, cell.y + j, cell.z + k}))
            return true;
        }
      }
    return false;
  }

  double supportPenalty(const GridIndex& cell)
  {
    const auto it = edge_penalties_.find(cell);
    if (it != edge_penalties_.end()) return it->second;
    // Beyond the target margin the penalty is identically zero.
    const double d = fast3d::multilevel::margin(cell, octree_->getResolution(),
        [this](const GridIndex& c) { return supported_cells_.count(c) != 0; },
        support_margin_m_);
    const double value = fast3d::multilevel::penalty(d, support_margin_m_);
    edge_penalties_.emplace(cell, value);
    return value;
  }

  void bridgeSmallGroundGaps()
  {
    if (ground_gap_cells_ <= 0 || traversable_cells_.empty() || !octree_) return;
    const double resolution = std::max(octree_->getResolution(), 1e-6);
    const int step_cells = std::max(0, static_cast<int>(std::floor(max_step_ / resolution + 1e-6)));
    const int dirs[4][2] = {{1, 0}, {0, 1}, {1, 1}, {1, -1}};
    const std::vector<GridIndex> seeds(traversable_cells_.begin(), traversable_cells_.end());
    std::vector<GridIndex> bridges;
    for (const auto & from : seeds) {
      for (const auto & dir : dirs) {
        for (int gap = 1; gap <= ground_gap_cells_; ++gap) {
          const int span = gap + 1;
          bool linked = false;
          int target_z = from.z;
          for (int dz = -step_cells; dz <= step_cells; ++dz) {
            const GridIndex to{from.x + dir[0] * span, from.y + dir[1] * span, from.z + dz};
            if (traversable_cells_.find(to) == traversable_cells_.end()) continue;
            target_z = to.z;
            linked = true;
            break;
          }
          if (!linked) continue;
          bool open = true;
          std::vector<GridIndex> mids;
          mids.reserve(static_cast<std::size_t>(gap));
          for (int i = 1; i <= gap; ++i) {
            const GridIndex mid{
              from.x + dir[0] * i,
              from.y + dir[1] * i,
              from.z + (target_z - from.z) * i / span};
            if (!isInsideMetricBounds(mid, true)) { open = false; break; }
            bool blocked = false;
            for (int hz = 0; hz <= step_cells; ++hz) {
              if (isOccupiedCell(GridIndex{mid.x, mid.y, mid.z + hz})) { blocked = true; break; }
            }
            if (blocked) { open = false; break; }
            if (traversable_cells_.find(mid) == traversable_cells_.end()) mids.push_back(mid);
          }
          if (!open || mids.empty()) continue;
          bridges.insert(bridges.end(), mids.begin(), mids.end());
        }
      }
    }
    std::size_t added = 0;
    for (const auto & cell : bridges) {
      if (!traversable_cells_.insert(cell).second) continue;
      ++added;
      const auto key = packXY(cell.x, cell.y);
      const auto it = lowest_traversable_z_per_xy_.find(key);
      if (it == lowest_traversable_z_per_xy_.end() || cell.z < it->second)
        lowest_traversable_z_per_xy_[key] = cell.z;
    }
    if (added > 0)
      ROS_INFO("Bridged %zu cells across ground gaps of up to %d cells", added, ground_gap_cells_);
  }

  bool isCellTraversable(const GridIndex & idx) const
  {
    if (!isInsideMetricBounds(idx, true)) return false;
    if (!hasFootprintSupport(idx)) return false;
    for (int z = idx.z - 1; z >= 0; --z) {
      const GridIndex below_idx{idx.x, idx.y, z};
      if (isOccupiedCell(below_idx)) break;
      if (preblocked_cells_.find(below_idx) != preblocked_cells_.end()) return false;
    }
    const double r = octree_->getResolution();
    const int n = std::max(1, static_cast<int>(std::ceil(robot_radius_ / r)));
    const double radius_sq = robot_radius_ * robot_radius_;
    for (int dx = -n; dx <= n; ++dx)
      for (int dy = -n; dy <= n; ++dy)
        for (int dz = 0; dz <= n; ++dz) {
          const double dist_x = static_cast<double>(dx) * r;
          const double dist_y = static_cast<double>(dy) * r;
          const double dist_z = static_cast<double>(dz) * r;
          if (dist_x*dist_x + dist_y*dist_y + dist_z*dist_z > radius_sq) continue;
          const GridIndex nearby_idx{
            idx.x + dx, idx.y + dy, idx.z + dz};
          if (preblocked_cells_.find(nearby_idx) != preblocked_cells_.end()) return false;
          if (isOccupiedCell(nearby_idx)) return false;
        }
    return true;
  }

  bool findNearestFreeCell(const GridIndex & seed, int radius_cells, GridIndex & out) const
  {
    // Snap onto the same cells A* is allowed to walk. A footprint test can
    // land on a voxel that has no neighbor in that set, and the search then
    // stops after the start cell.
    const bool use_set = terrain_body_clearance_ || !traversable_cells_.empty();
    auto ok = [&](const GridIndex & cell) {
      if (use_set) return traversable_cells_.find(cell) != traversable_cells_.end();
      return isCellTraversable(cell);
    };
    if (ok(seed)) { out = seed; return true; }
    if (multilevel_search_)
      return fast3d::multilevel::snap(seed, radius_cells, ok, out);
    for (int r = 1; r <= radius_cells; ++r)
      for (int dz = 0; dz <= r; ++dz)
        for (int dx = -r; dx <= r; ++dx)
          for (int dy = -r; dy <= r; ++dy) {
            if (std::max({std::abs(dx), std::abs(dy), std::abs(dz)}) != r) continue;
            GridIndex c1{seed.x + dx, seed.y + dy, seed.z + dz};
            if (ok(c1)) { out = c1; return true; }
            if (dz > 0) {
              GridIndex c2{seed.x + dx, seed.y + dy, seed.z - dz};
              if (ok(c2)) { out = c2; return true; }
            }
          }
    return false;
  }

  std::vector<GridIndex> make26Directions() const
  {
    std::vector<GridIndex> dirs;
    dirs.reserve(26);
    for (int dx = -1; dx <= 1; ++dx)
      for (int dy = -1; dy <= 1; ++dy)
        for (int dz = -1; dz <= 1; ++dz) {
          if (dx == 0 && dy == 0 && dz == 0) continue;
          dirs.push_back(GridIndex{dx, dy, dz});
        }
    return dirs;
  }

  std::vector<GridIndex> reconstructPath(
    const std::unordered_map<GridIndex, GridIndex, GridIndexHash> & came_from,
    GridIndex current) const
  {
    std::vector<GridIndex> path;
    path.push_back(current);
    while (came_from.find(current) != came_from.end()) {
      current = came_from.at(current);
      path.push_back(current);
    }
    std::reverse(path.begin(), path.end());
    return path;
  }

  bool planAndPublish()
  {
    planning_in_progress_ = true; ++plan_seq_;
    status_phase_ = "planning"; status_reason_.clear();
    status_iterations_ = 0;
    const ros::WallTime started = ros::WallTime::now();
    publishStatus();
    const bool ok = searchAndPublish();
    status_duration_ms_ = (ros::WallTime::now() - started).toSec() * 1000.0;
    planning_in_progress_ = false;
    status_phase_ = ok ? "path_ready" : "failed";
    if (!ok) {
      if (status_reason_.empty()) status_reason_ = "no_connected_path";
      publishClearedPath();
    }
    publishStatus();
    return ok;
  }

  bool searchAndPublish()
  {
    if (layers_dirty_) {
      refreshMapLayers();
      layers_dirty_ = false;
    }
    const ros::WallTime started=ros::WallTime::now();
    const GridIndex start_raw = worldToGrid(start_point_.point.x, start_point_.point.y, start_point_.point.z);
    const GridIndex goal_raw = worldToGrid(goal_point_.point.x, goal_point_.point.y, goal_point_.point.z);
    GridIndex start = start_raw, goal = goal_raw;
    if (!findNearestFreeCell(start_raw, snap_search_radius_cells_, start)) {
      const auto p = gridToWorld(start_raw);
      ROS_ERROR("Start [%.2f,%.2f,%.2f] is occupied/out of map and no free cell within %d cells. "
                "Use '2D Pose Estimate' in RViz to click on a valid floor area.",
                p.x(), p.y(), p.z(), snap_search_radius_cells_);
      status_reason_ = "start_not_traversable"; return false;
    }
    if (!findNearestFreeCell(goal_raw, snap_search_radius_cells_, goal)) {
      const auto p = gridToWorld(goal_raw);
      ROS_ERROR("Goal [%.2f,%.2f,%.2f] is occupied/out of map and no free cell within %d cells. "
                "Try clicking above the floor surface, not on it.",
                p.x(), p.y(), p.z(), snap_search_radius_cells_);
      status_reason_ = "goal_not_traversable"; return false;
    }
    const std::vector<GridIndex> directions = make26Directions();
    if (connected_endpoint_fallback_) {
      const auto endpoint_score = [&](const GridIndex &candidate) {
          if (std::max({std::abs(candidate.x-goal_raw.x),std::abs(candidate.y-goal_raw.y),
                        std::abs(candidate.z-goal_raw.z)}) > snap_search_radius_cells_)
            return std::numeric_limits<double>::infinity();
          const auto point=gridToWorld(candidate);
          const double dx=point.x()-goal_point_.point.x, dy=point.y()-goal_point_.point.y;
          const double dz=fast3d::publishedRouteHeight(point.z(),octree_->getResolution(),publish_support_surface_)-goal_point_.point.z;
          // Stairs are traversable. Any connected cell inside the snap radius
          // is a valid endpoint, including one the dog has to step up onto.
          return dx*dx+dy*dy+dz*dz;
        };
      const bool initial_within_bounds=std::isfinite(endpoint_score(goal));
      const auto result = fast3d::connectedEndpoint(
        start, goal, traversable_cells_, directions,
        [&](const GridIndex &a, const GridIndex &b) { return isTerrainEdgeAllowed(a,b); },endpoint_score,
        [&]() { return (ros::WallTime::now()-started).toSec()*1000 > planning_budget_ms_; },
        static_cast<std::size_t>(max_search_cells_),initial_within_bounds);
      if (result.kind==fast3d::EndpointKind::Budget) {
        status_reason_="search_budget_exceeded";
        ROS_WARN("Endpoint connectivity check exceeded the existing planning budget");
        return false;
      }
      if (result.kind==fast3d::EndpointKind::Disconnected) {
        status_reason_=initial_within_bounds ? "no_connected_path" : "goal_not_traversable";
        ROS_WARN("No connected endpoint inside the snap radius; start component=%zu cells",result.discovered);
        return false;
      }
      if (result.kind==fast3d::EndpointKind::Fallback) {
        const auto previous=gridToWorld(goal), replacement=gridToWorld(result.endpoint);
        ROS_WARN("Terrain goal endpoint [%.2f,%.2f,%.2f]; using bounded connected measured cell [%.2f,%.2f,%.2f]",
                 previous.x(),previous.y(),previous.z(),replacement.x(),replacement.y(),replacement.z());
        goal=result.endpoint;
      }
    }
    if (!(start == start_raw)) {
      const auto sp = gridToWorld(start_raw);
      const auto p = gridToWorld(start);
      ROS_INFO("Start [%.2f,%.2f,%.2f] snapped to free cell: [%.2f, %.2f, %.2f]",
               sp.x(), sp.y(), sp.z(), p.x(), p.y(), p.z());
    }
    if (!(goal == goal_raw)) {
      const auto gp = gridToWorld(goal_raw);
      const auto p = gridToWorld(goal);
      ROS_INFO("Goal [%.2f,%.2f,%.2f] snapped to free cell: [%.2f, %.2f, %.2f]",
               gp.x(), gp.y(), gp.z(), p.x(), p.y(), p.z());
    }

    std::priority_queue<QueueNode, std::vector<QueueNode>, QueueNodeCompare> open_set;
    std::unordered_map<GridIndex, double, GridIndexHash> g_score;
    std::unordered_map<GridIndex, GridIndex, GridIndexHash> came_from;
    std::unordered_set<GridIndex, GridIndexHash> closed_set;
    g_score[start] = 0.0;
    open_set.push(QueueNode{start, euclidean(start, goal), 0.0});
    int iters = 0;

    while (!open_set.empty() && iters < max_iterations_) {
      if((ros::WallTime::now()-started).toSec()*1000>planning_budget_ms_ ||
         g_score.size()>static_cast<std::size_t>(max_search_cells_)) {
        status_iterations_ = iters; status_reason_ = "search_budget_exceeded";
        ROS_WARN("A* resource budget exceeded");return false;
      }
      const QueueNode current = open_set.top();
      open_set.pop();
      ++iters;
      status_iterations_ = iters;
      if (closed_set.find(current.idx) != closed_set.end()) continue;
      closed_set.insert(current.idx);
      if (current.idx == goal) {
        const auto cells = reconstructPath(came_from, current.idx);
        if (segment_capture_ != nullptr) {
          *segment_capture_ = cells;
          return true;
        }
        publishPath(cells);
        ROS_INFO("A* path found in %d iterations. waypoints=%zu", iters, cells.size());
        return true;
      }
      for (const auto & d : directions) {
        GridIndex nbr{current.idx.x + d.x, current.idx.y + d.y, current.idx.z + d.z};
        if (closed_set.find(nbr) != closed_set.end()) continue;
        // rebuildDerivedLayers is the expensive map pass; use its immutable
        // traversability index during A* instead of repeating octomap footprint
        // searches for every relaxation.
        if (traversable_cells_.find(nbr) == traversable_cells_.end()) continue;
        if (!isTerrainEdgeAllowed(current.idx, nbr)) continue;
        double tentative_g = current.g + euclidean(current.idx, nbr) +
          terrainEdgeCost(current.idx, nbr);
        if (multilevel_search_ && support_edge_weight_ > 0)
          tentative_g += support_edge_weight_ * supportPenalty(nbr);
        if (enable_preblocked_costmap_)
          tentative_g += preblocked_costmap_weight_ * getPreblockedCost(nbr);
        auto g_it = g_score.find(nbr);
        if (g_it == g_score.end() || tentative_g < g_it->second) {
          came_from[nbr] = current.idx;
          g_score[nbr] = tentative_g;
          open_set.push(QueueNode{nbr, tentative_g + euclidean(nbr, goal), tentative_g});
        }
      }
    }

    const auto sp = gridToWorld(start);
    const auto gp = gridToWorld(goal);
    if (iters >= max_iterations_) {
      status_reason_ = "iteration_limit";
      ROS_WARN("A* exhausted max_iterations (%d). Explored %zu cells. "
               "start=[%.2f,%.2f,%.2f] goal=[%.2f,%.2f,%.2f] dist=%.2f",
               max_iterations_, closed_set.size(),
               sp.x(), sp.y(), sp.z(), gp.x(), gp.y(), gp.z(),
               euclidean(start, goal) * octree_->getResolution());
    } else {
      ROS_WARN("A* open set empty after %d iterations. Explored %zu cells (disconnected regions). "
               "start=[%.2f,%.2f,%.2f] goal=[%.2f,%.2f,%.2f]",
               iters, closed_set.size(),
               sp.x(), sp.y(), sp.z(), gp.x(), gp.y(), gp.z());
    }
    return false;
  }

  void publishPath(const std::vector<GridIndex> & cells, nav_msgs::Path *capture = nullptr)
  {
    nav_msgs::Path path_msg;
    path_msg.header.stamp = ros::Time::now();
    path_msg.header.frame_id = frame_id_;
    path_msg.poses.reserve(cells.size());
    visualization_msgs::Marker m;
    m.header = path_msg.header;
    m.ns = "fast3d_path";
    m.id = 0;
    m.type = visualization_msgs::Marker::LINE_STRIP;
    m.action = visualization_msgs::Marker::ADD;
    m.scale.x = 0.32;
    m.color.r = 0.1F; m.color.g = 0.95F; m.color.b = 0.95F; m.color.a = 1.0F;
    m.pose.orientation.w = 1.0;
    for (std::size_t i = 0; i < cells.size(); ++i) {
      const auto p = gridToWorld(cells[i]);
      // Decide the visual / pose z for this waypoint. Both project_path_to_ground
      // and the legacy marker-only flag default to true, so by default we drop
      // every waypoint's z to the floor of its (x,y) column. The controller
      // remains 2D-only, but the lookahead sphere (which reads pose.z) and the
      // cyan ribbon now sit on the same plane the robot actually drives on.
      double pose_z = p.z();
      double marker_z = p.z();
      const auto key = packXY(cells[i].x, cells[i].y);
      auto it = lowest_traversable_z_per_xy_.find(key);
      if (it != lowest_traversable_z_per_xy_.end()) {
        const auto ground = gridToWorld(GridIndex{cells[i].x, cells[i].y, it->second});
        if (project_path_to_ground_) pose_z = ground.z();
        if (project_path_marker_to_ground_) marker_z = ground.z();
      }
      pose_z=fast3d::publishedRouteHeight(pose_z,octree_->getResolution(),publish_support_surface_);
      marker_z=fast3d::publishedRouteHeight(marker_z,octree_->getResolution(),publish_support_surface_);

      geometry_msgs::PoseStamped pose;
      pose.header = path_msg.header;
      pose.pose.position.x = p.x();
      pose.pose.position.y = p.y();
      pose.pose.position.z = pose_z;
      pose.pose.orientation.w = 1.0;
      if (has_goal_pose_ && i + 1 == cells.size())
        pose.pose.orientation = goal_pose_.pose.orientation;
      path_msg.poses.push_back(pose);

      geometry_msgs::Point q;
      q.x = p.x(); q.y = p.y();
      q.z = marker_z;
      m.points.push_back(q);
    }
    if (capture != nullptr) {
      *capture = path_msg;
      return;
    }
    status_path_points_ = cells.size();
    status_path_stamp_ = path_msg.header.stamp.toSec();
    status_path_sequence_ = plan_seq_;
    have_path_ = true;
    if (!path_msg.poses.empty()) status_path_end_ = path_msg.poses.back().pose.position;
    path_pub_.publish(path_msg);
    path_marker_pub_.publish(m);
  }

  bool captureSegment(const geometry_msgs::Point &start, const geometry_msgs::Point &goal,
                      nav_msgs::Path &path, std::string &reason, geometry_msgs::Point *grid_end = nullptr)
  {
    if (!finitePoint(start) || !finitePoint(goal)) {
      reason = "invalid_point";
      return false;
    }
    if (!map_ready_ || !octree_) {
      reason = "map_not_ready";
      return false;
    }
    if (planning_in_progress_ || segment_capture_ != nullptr) {
      reason = "busy";
      return false;
    }
    const auto saved_start = start_point_;
    const auto saved_goal = goal_point_;
    const bool saved_pose = has_goal_pose_;
    const std::string saved_phase = status_phase_;
    const std::string saved_reason = status_reason_;
    const int saved_iterations = status_iterations_;
    const std::size_t saved_points = status_path_points_;
    const double saved_stamp = status_path_stamp_;
    const auto saved_end = status_path_end_;
    const bool saved_have_path = have_path_;
    planning_in_progress_ = true;
    has_goal_pose_ = false;
    start_point_.point = start;
    goal_point_.point = goal;
    std::vector<GridIndex> cells;
    segment_capture_ = &cells;
    const bool ok = searchAndPublish();
    if (ok) publishPath(cells, &path);
    const std::string failure = status_reason_;
    segment_capture_ = nullptr;
    start_point_ = saved_start;
    goal_point_ = saved_goal;
    has_goal_pose_ = saved_pose;
    status_phase_ = saved_phase;
    status_reason_ = saved_reason;
    status_iterations_ = saved_iterations;
    status_path_points_ = saved_points;
    status_path_stamp_ = saved_stamp;
    status_path_end_ = saved_end;
    have_path_ = saved_have_path;
    planning_in_progress_ = false;
    if (!ok || path.poses.empty()) {
      reason = failure.empty() ? "no_connected_path" : failure;
      return false;
    }
    if (grid_end != nullptr) {
      const auto endpoint = gridToWorld(cells.back());
      grid_end->x = endpoint.x();
      grid_end->y = endpoint.y();
      grid_end->z = endpoint.z();
    }
    reason.clear();
    return true;
  }

  bool handlePlanSegment(fast3d_msgs::PlanSegment::Request &req,
                         fast3d_msgs::PlanSegment::Response &res)
  {
    geometry_msgs::Point start, goal;
    start.x = req.start_x; start.y = req.start_y; start.z = req.start_z;
    goal.x = req.goal_x; goal.y = req.goal_y; goal.z = req.goal_z;
    nav_msgs::Path path;
    res.success = captureSegment(start, goal, path, res.reason);
    if (!res.success) return true;
    res.xs.reserve(path.poses.size());
    res.ys.reserve(path.poses.size());
    res.zs.reserve(path.poses.size());
    for (const auto & pose : path.poses) {
      res.xs.push_back(pose.pose.position.x);
      res.ys.push_back(pose.pose.position.y);
      res.zs.push_back(pose.pose.position.z);
    }
    return true;
  }

  static bool finitePoint(const geometry_msgs::Point &point)
  {
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
  }

  static fast3d::PatrolPoint xy(const geometry_msgs::Point &point)
  {
    return {point.x, point.y};
  }

  bool patrolActive() const
  {
    return patrol_phase_ == "planning" || patrol_phase_ == "running" ||
      patrol_phase_ == "dwell" || patrol_phase_ == "stopping";
  }

  bool freshPatrolOdom(const ros::WallTime &now) const
  {
    return !patrol_odom_at_.isZero() && (now - patrol_odom_at_).toSec() <= 0.35;
  }

  bool freshPatrolBoard(const ros::WallTime &now) const
  {
    return !patrol_board_at_.isZero() && (now - patrol_board_at_).toSec() <= 0.8 && patrol_board_navigation_;
  }

  void publishPatrolStatus(const std::string &reason = "")
  {
    fast3d_msgs::PatrolStatus msg;
    msg.execution_id = patrol_.execution_id;
    msg.phase = patrol_phase_;
    msg.index = patrol_index_;
    msg.block = patrol_block_;
    msg.reason = reason;
    if (patrol_phase_ == "dwell") {
      msg.dwell_remaining = std::max(0.0, (patrol_dwell_until_ - ros::WallTime::now()).toSec());
    }
    patrol_status_pub_.publish(msg);
    patrol_status_at_ = ros::WallTime::now();
  }

  void finishPatrol(const std::string &phase, const std::string &reason)
  {
    patrol_terminal_phase_ = phase;
    patrol_terminal_reason_ = reason;
    patrol_phase_ = "stopping";
    patrol_stop_at_ = ros::WallTime::now();
    patrol_path_.poses.clear();
    publishClearedPath();
    publishPatrolStatus();
  }

  void beginPatrolBlock()
  {
    ++patrol_block_;
    patrol_phase_ = "planning";
    patrol_path_.poses.clear();
    patrol_gates_.clear();
    patrol_plan_index_ = patrol_index_;
    patrol_path_ready_ = false;
    patrol_terminal_reached_ = false;
    patrol_segment_start_ = patrol_odom_.pose.pose.position;
    patrol_segment_start_.z = fast3d::standingStartFromBody(patrol_segment_start_.z, auto_start_z_offset_);
    publishPatrolStatus();
  }

  bool handleStartPatrol(fast3d_msgs::StartPatrol::Request &req, fast3d_msgs::StartPatrol::Response &res)
  {
    const std::size_t count = req.points.size();
    if (req.execution_id.empty() || count == 0 || count > 32 || req.pass_through.size() != count ||
        req.dwell_s.size() != count || req.pass_through.back()) {
      res.reason = "invalid_route";
      return true;
    }
    for (std::size_t i = 0; i < count; ++i) {
      if (!finitePoint(req.points[i]) || !std::isfinite(req.dwell_s[i]) || req.dwell_s[i] < 0.0 || req.dwell_s[i] > 120.0) {
        res.reason = "invalid_route";
        return true;
      }
    }
    const auto now = ros::WallTime::now();
    if (patrolActive() || has_goal_) res.reason = "busy";
    else if (!map_ready_) res.reason = "map_not_ready";
    else if (!freshPatrolOdom(now)) res.reason = "odom_unavailable";
    else if (req.require_board_feedback && !freshPatrolBoard(now)) res.reason = "drive_unavailable";
    if (!res.reason.empty()) return true;
    patrol_ = req;
    patrol_index_ = patrol_block_ = 0;
    beginPatrolBlock();
    res.success = true;
    return true;
  }

  void publishPatrolPath()
  {
    const auto stamp = ros::Time::now();
    patrol_path_.header.stamp = stamp;
    patrol_path_.header.frame_id = frame_id_;
    visualization_msgs::Marker marker;
    marker.header = patrol_path_.header;
    marker.ns = "fast3d_path";
    marker.id = 0;
    marker.type = visualization_msgs::Marker::LINE_STRIP;
    marker.action = visualization_msgs::Marker::ADD;
    marker.scale.x = 0.32;
    marker.color.r = 0.1F; marker.color.g = 0.95F; marker.color.b = 0.95F; marker.color.a = 1.0F;
    marker.pose.orientation.w = 1.0;
    std::vector<fast3d::PatrolPoint> path;
    path.reserve(patrol_path_.poses.size());
    for (auto &pose : patrol_path_.poses) {
      pose.header.stamp = stamp;
      marker.points.push_back(pose.pose.position);
      path.push_back(xy(pose.pose.position));
    }
    patrol_progress_.begin(std::move(path), xy(patrol_odom_.pose.pose.position));
    patrol_progress_anchor_ = 0.0;
    patrol_motion_at_ = ros::WallTime::now();
    patrol_settled_since_ = ros::WallTime();
    patrol_pass_index_ = 0;
    patrol_phase_ = "running";
    if (patrol_path_.poses.size() >= 2) {
      path_pub_.publish(patrol_path_);
      path_marker_pub_.publish(marker);
    }
    publishPatrolStatus();
  }

  void planNextPatrolLeg()
  {
    const auto i = patrol_plan_index_;
    nav_msgs::Path leg;
    std::string reason;
    if (!captureSegment(patrol_segment_start_, patrol_.points[i], leg, reason, &patrol_segment_start_)) {
      finishPatrol("failed", reason);
      return;
    }
    if (fast3d::distance(xy(leg.poses.back().pose.position), xy(patrol_.points[i])) > 0.35) {
      finishPatrol("failed", "route_point_snap");
      return;
    }
    for (auto &pose : leg.poses) {
      const auto &p = pose.pose.position;
      if (!patrol_path_.poses.empty()) {
        const auto &last = patrol_path_.poses.back().pose.position;
        if (fast3d::distance(xy(p), xy(last)) < 1e-6 && std::abs(p.z - last.z) < 1e-6) continue;
      }
      pose.header.seq = 0;
      patrol_path_.poses.push_back(std::move(pose));
    }
    if (patrol_.pass_through[i]) {
      patrol_path_.poses.back().header.seq = 1;
      patrol_gates_.push_back(patrol_path_.poses.size() - 1);
      ++patrol_plan_index_;
    } else {
      patrol_path_ready_ = true;
    }
  }

  bool patrolStopped(const ros::WallTime &now) const
  {
    const auto &position = patrol_odom_.pose.pose.position;
    const auto &target = patrol_path_.poses.back().pose.position;
    return fast3d::distance(xy(position), xy(target)) <= 0.15 && std::abs(position.z - target.z) < 0.60 &&
      patrolBodyStopped() &&
      (!patrol_.require_board_feedback || (freshPatrolBoard(now) && patrol_board_stopped_));
  }

  bool patrolBodyStopped() const
  {
    const auto &velocity = patrol_odom_.twist.twist;
    return std::hypot(velocity.linear.x, velocity.linear.y) <= 0.035 && std::abs(velocity.angular.z) <= 0.06;
  }

  void onPatrolOdom(const nav_msgs::Odometry::ConstPtr &msg)
  {
    if (msg->header.frame_id != frame_id_ || !finitePoint(msg->pose.pose.position) ||
        msg->header.stamp <= patrol_odom_.header.stamp) return;
    patrol_odom_ = *msg;
    patrol_odom_at_ = ros::WallTime::now();
    if (patrol_phase_ != "running") return;
    const double progress = patrol_progress_.update(xy(msg->pose.pose.position));
    if (progress - patrol_progress_anchor_ >= 0.04) {
      patrol_progress_anchor_ = progress;
      patrol_motion_at_ = patrol_odom_at_;
    }
    while (patrol_pass_index_ < patrol_gates_.size() &&
           patrol_gates_[patrol_pass_index_] + 1 < patrol_path_.poses.size() &&
           patrol_progress_.crossed(patrol_gates_[patrol_pass_index_], 0.30)) {
      ++patrol_pass_index_;
      ++patrol_index_;
      publishPatrolStatus();
    }
  }

  void onPatrolBoard(const std_msgs::String::ConstPtr &msg)
  {
    namespace pt = boost::property_tree;
    try {
      std::istringstream input(msg->data);
      pt::ptree state;
      pt::read_json(input, state);
      patrol_board_navigation_ = state.get("ok", false) && state.get("rc_fresh", false) &&
        state.get("controller_fresh", false) && state.get("control_source", "") == "navigation" &&
        state.get("state", "") == "RL";
      const auto applied = state.get_child_optional("applied_velocity");
      if (!applied || applied->size() != 3) {
        patrol_board_stopped_ = false;
      } else {
        patrol_board_stopped_ = std::all_of(applied->begin(), applied->end(), [](const auto &entry) {
          return std::abs(entry.second.template get_value<double>()) <= 0.04;
        });
      }
      patrol_board_at_ = ros::WallTime::now();
    } catch (const pt::ptree_error &) {
      patrol_board_navigation_ = false;
      patrol_board_stopped_ = false;
    }
  }

  void patrolTick(const ros::WallTimerEvent &)
  {
    if (!patrolActive()) return;
    const auto now = ros::WallTime::now();
    if (patrol_phase_ == "stopping") {
      const bool body_stopped = patrol_odom_at_ > patrol_stop_at_ && freshPatrolOdom(now) && patrolBodyStopped();
      const bool board_stopped = !patrol_.require_board_feedback ||
        (patrol_board_at_ > patrol_stop_at_ && (now - patrol_board_at_).toSec() <= 0.8 && patrol_board_stopped_);
      if (body_stopped && board_stopped) {
        patrol_phase_ = patrol_terminal_phase_;
        publishPatrolStatus(patrol_terminal_reason_);
      } else if ((now - patrol_stop_at_).toSec() >= 2.0) {
        patrol_phase_ = "failed";
        publishPatrolStatus("stop_unconfirmed");
      }
      return;
    }
    if (!freshPatrolOdom(now)) {
      finishPatrol("failed", "odom_unavailable");
      return;
    }
    if (patrol_.require_board_feedback && !freshPatrolBoard(now)) {
      finishPatrol("failed", "drive_unavailable");
      return;
    }
    if (patrol_phase_ == "planning") {
      if (patrol_path_ready_) publishPatrolPath();
      else {
        if ((now - patrol_status_at_).toSec() >= 1.0) publishPatrolStatus();
        planNextPatrolLeg();
      }
      return;
    }
    const bool reached = patrol_terminal_reached_ || patrol_path_.poses.size() == 1;
    const bool prior_gates_done = patrol_pass_index_ == patrol_gates_.size() ||
      patrol_gates_[patrol_pass_index_] + 1 == patrol_path_.poses.size();
    const bool stopped = reached && prior_gates_done && patrolStopped(now);
    if (patrol_phase_ == "dwell") {
      if (!stopped) {
        patrol_phase_ = "running";
        patrol_settled_since_ = ros::WallTime();
        patrol_motion_at_ = now;
        publishPatrolStatus();
      } else if (now >= patrol_dwell_until_) {
        ++patrol_index_;
        if (patrol_index_ == patrol_.points.size()) finishPatrol("finished", "completed");
        else beginPatrolBlock();
      } else if ((now - patrol_status_at_).toSec() >= 1.0) {
        publishPatrolStatus();
      }
      return;
    }
    if (stopped) {
      if (patrol_settled_since_.isZero()) patrol_settled_since_ = now;
      if ((now - patrol_settled_since_).toSec() >= 0.40) {
        // A PASS sharing the terminal cell is visited at the confirmed stop.
        // Do not wait for the robot to drive through the terminal gate.
        patrol_index_ += patrol_gates_.size() - patrol_pass_index_;
        patrol_pass_index_ = patrol_gates_.size();
        patrol_phase_ = "dwell";
        patrol_dwell_until_ = now + ros::WallDuration(patrol_.dwell_s[patrol_index_]);
        publishPatrolStatus();
      }
    } else {
      patrol_settled_since_ = ros::WallTime();
      if ((now - patrol_motion_at_).toSec() > 20.0) finishPatrol("failed", "no_route_progress");
    }
    if (patrol_phase_ == "running" && (now - patrol_status_at_).toSec() >= 1.0)
      publishPatrolStatus();
  }

  ros::NodeHandle nh_;
  std::string frame_id_, map_id_, source_world_file_;
  std::string base_frame_, base_frame_candidates_;
  double robot_radius_, preblocked_costmap_weight_;
  double support_min_ratio_{0.50};
  double max_step_{0.12};
  double max_slope_{0.45};
  double terrain_cost_weight_{0.25};
  bool multilevel_search_{false};
  double support_edge_weight_{6.0}, support_margin_m_{0.56};
  std::unordered_set<GridIndex, GridIndexHash> supported_cells_;
  std::unordered_map<GridIndex, double, GridIndexHash> edge_penalties_;
  double tf_lookup_timeout_;
  int max_iterations_, snap_search_radius_cells_;
  double planning_budget_ms_{1500};int max_search_cells_{150000};
  bool require_ground_support_, strict_direct_ground_support_;
  bool enable_terrain_edge_check_{true};
  int ground_support_xy_radius_cells_, ground_support_depth_cells_, ground_gap_cells_{0};
  bool enable_preblocked_costmap_, enable_preprocess_mask_{true}, lowest_traversable_only_;
  bool bounds_ready_{false};
  bool connected_endpoint_fallback_{false};  // launch-time terrain option
  bool terrain_body_clearance_{false};
  double terrain_body_radius_{0.36},terrain_body_height_{1.25};
  double terrain_body_min_height_{0.0},auto_start_z_offset_{0.0};
  bool publish_support_surface_{false};
  std::string start_source_{"unset"};
  double bounds_min_[3]{}, bounds_max_[3]{};
  bool auto_start_from_tf_, project_path_marker_to_ground_, project_path_to_ground_;
  int preblocked_costmap_radius_cells_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::unordered_map<std::int64_t, int> lowest_traversable_z_per_xy_;

  bool map_ready_, has_start_, has_goal_, has_goal_pose_, have_path_;
  bool layers_dirty_{true};
  bool planning_in_progress_;
  std::vector<GridIndex> *segment_capture_{nullptr};
  ros::WallTime last_plan_wall_;
  std::uint64_t plan_seq_, last_octomap_hash_;
  geometry_msgs::PointStamped start_point_;
  geometry_msgs::PointStamped goal_point_;
  geometry_msgs::PoseStamped goal_pose_;
  std::shared_ptr<octomap::OcTree> octree_;
  mutable const std::unordered_set<GridIndex, GridIndexHash> * occupied_index_{nullptr};
  std::unordered_set<GridIndex, GridIndexHash> traversable_cells_;
  std::unordered_set<GridIndex, GridIndexHash> preblocked_cells_;
  std::unordered_set<GridIndex, GridIndexHash> external_preblocked_cells_;
  std::unordered_set<GridIndex, GridIndexHash> no_entry_cells_;
  std::unordered_map<GridIndex, double, GridIndexHash> preblocked_costmap_;

  ros::Subscriber octomap_sub_, start_sub_, goal_sub_, goal_pose_sub_, initialpose_sub_;
  ros::Subscriber stop_navigation_sub_, goal_reached_sub_;
  ros::Subscriber patrol_odom_sub_, patrol_board_sub_;
  ros::Time goal_accepted_at_;
  ros::Subscriber external_preblocked_sub_, edited_occupied_sub_;
  ros::Subscriber no_entry_sub_;
  ros::Publisher path_pub_, path_marker_pub_, octomap_pub_;
  ros::Publisher status_pub_;
  ros::WallTimer status_timer_;
  ros::Publisher patrol_status_pub_;
  ros::WallTimer patrol_timer_;
  ros::ServiceServer start_patrol_srv_;
  fast3d_msgs::StartPatrol::Request patrol_;
  std::string patrol_phase_, patrol_terminal_phase_, patrol_terminal_reason_;
  std::size_t patrol_index_{0}, patrol_block_{0}, patrol_plan_index_{0}, patrol_pass_index_{0};
  std::vector<std::size_t> patrol_gates_;
  nav_msgs::Path patrol_path_;
  nav_msgs::Odometry patrol_odom_;
  geometry_msgs::Point patrol_segment_start_;
  ros::WallTime patrol_odom_at_, patrol_board_at_, patrol_status_at_, patrol_motion_at_,
    patrol_settled_since_, patrol_dwell_until_, patrol_stop_at_;
  bool patrol_board_navigation_{false}, patrol_board_stopped_{false}, patrol_path_ready_{false};
  bool patrol_terminal_reached_{false};
  double patrol_progress_anchor_{0.0};
  fast3d::PatrolProgress patrol_progress_;
  std::string status_phase_{"waiting_map"}, status_reason_;
  int status_iterations_{0};
  std::size_t status_path_points_{0};
  std::uint64_t status_path_sequence_{0};
  double status_duration_ms_{0.0};
  double status_path_stamp_{0.0};
  geometry_msgs::Point status_path_end_;
  ros::Publisher preblocked_marker_pub_, traversable_marker_pub_, risk_cost_pub_;
  ros::ServiceServer get_meta_srv_, export_snapshot_srv_, reload_params_srv_, plan_segment_srv_;
};

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "fast3d_path_node");
  Fast3DPathNode node;
  ros::spin();
  return 0;
}
