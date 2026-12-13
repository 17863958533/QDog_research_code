#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <queue>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <ros/ros.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <nav_msgs/Path.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/Bool.h>
#include <std_srvs/Trigger.h>
#include <visualization_msgs/Marker.h>
#include <octomap/OcTree.h>
#include <octomap_msgs/Octomap.h>
#include <octomap_msgs/conversions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <geonav3d_msgs/ExportNavigationSnapshot.h>
#include <geonav3d_msgs/GetNavigationMapMeta.h>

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
  std::size_t operator()(const GridIndex & k) const
  {
    const std::size_t h1 = std::hash<int>{}(k.x);
    const std::size_t h2 = std::hash<int>{}(k.y);
    const std::size_t h3 = std::hash<int>{}(k.z);
    return h1 ^ (h2 << 1) ^ (h3 << 2);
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

class GeoNav3DPathNode
{
public:
  GeoNav3DPathNode()
  : nh_("~"),
    map_ready_(false),
    has_start_(false),
    has_goal_(false),
    has_goal_pose_(false),
    planning_in_progress_(false),
    plan_seq_(0),
    last_success_seq_(0),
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
    nh_.param<bool>("require_ground_support", require_ground_support_, true);
    nh_.param<bool>("strict_direct_ground_support", strict_direct_ground_support_, true);
    nh_.param<int>("ground_support_xy_radius_cells", ground_support_xy_radius_cells_, 1);
    nh_.param<int>("ground_support_depth_cells", ground_support_depth_cells_, 2);
    nh_.param<double>("support_min_ratio", support_min_ratio_, 0.50);
    nh_.param<double>("max_step", max_step_, 0.12);
    nh_.param<double>("max_slope", max_slope_, 0.45);
    nh_.param<double>("terrain_cost_weight", terrain_cost_weight_, 0.25);
    nh_.param<bool>("enable_terrain_edge_check", enable_terrain_edge_check_, true);
    nh_.param<bool>("enable_preblocked_costmap", enable_preblocked_costmap_, true);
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
    octomap_sub_ = gnh.subscribe(octomap_topic, 1, &GeoNav3DPathNode::onOctomap, this);
    start_sub_ = gnh.subscribe(start_topic, 1, &GeoNav3DPathNode::onStart, this);
    goal_sub_ = gnh.subscribe(goal_topic, 1, &GeoNav3DPathNode::onGoal, this);
    goal_pose_sub_ = gnh.subscribe(goal_pose_topic, 1, &GeoNav3DPathNode::onGoalPose, this);
    initialpose_sub_ = gnh.subscribe(initialpose_topic, 1, &GeoNav3DPathNode::onInitialPose, this);
    stop_navigation_sub_ = gnh.subscribe(stop_navigation_topic, 2, &GeoNav3DPathNode::onStopNavigation, this);
    external_preblocked_sub_ = gnh.subscribe(external_preblocked_marker_topic, 1, &GeoNav3DPathNode::onExternalPreblockedMarker, this);
    no_entry_sub_ = gnh.subscribe(no_entry_marker_topic, 1, &GeoNav3DPathNode::onNoEntryMarker, this);
    edited_occupied_sub_ = gnh.subscribe(edited_occupied_marker_topic, 1, &GeoNav3DPathNode::onEditedOccupiedMarker, this);

    path_pub_ = gnh.advertise<nav_msgs::Path>(path_topic, 1, true);
    path_marker_pub_ = gnh.advertise<visualization_msgs::Marker>(path_marker_topic, 1, true);
    octomap_pub_ = gnh.advertise<octomap_msgs::Octomap>(octomap_topic, 1, true);
    preblocked_marker_pub_ = gnh.advertise<visualization_msgs::Marker>(preblocked_marker_topic, 1, true);
    traversable_marker_pub_ = gnh.advertise<visualization_msgs::Marker>(traversable_marker_topic, 1, true);
    risk_cost_pub_ = gnh.advertise<sensor_msgs::PointCloud2>(risk_cost_topic, 1, true);

    get_meta_srv_ = nh_.advertiseService("get_meta", &GeoNav3DPathNode::handleGetMapMeta, this);
    export_snapshot_srv_ = nh_.advertiseService("export_snapshot", &GeoNav3DPathNode::handleExportSnapshot, this);
    reload_params_srv_ = nh_.advertiseService(
      "reload_params", &GeoNav3DPathNode::handleReloadParams, this);

    ROS_INFO("geonav3d_path_node started. octomap=%s start=%s goal=%s path=%s",
      octomap_topic.c_str(), start_topic.c_str(), goal_topic.c_str(), path_topic.c_str());
  }

private:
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

    if (map_ready_) {
      rebuildPreblockedCells();
      rebuildDerivedLayers();
      rebuildPreblockedCostmap();
    }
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

  bool handleGetMapMeta(geonav3d_msgs::GetNavigationMapMeta::Request & /*req*/,
                        geonav3d_msgs::GetNavigationMapMeta::Response & res)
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

  bool handleExportSnapshot(geonav3d_msgs::ExportNavigationSnapshot::Request & req,
                            geonav3d_msgs::ExportNavigationSnapshot::Response & res)
  {
    if (!map_ready_ || !octree_) {
      res.success = false;
      res.message = "octomap not ready";
      res.snapshot_stamp = ros::Time::now();
      return true;
    }
    if (req.recompute_layers) {
      rebuildPreblockedCells();
      rebuildDerivedLayers();
      rebuildPreblockedCostmap();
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
    rebuildPreblockedCells();
    rebuildDerivedLayers();
    rebuildPreblockedCostmap();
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
    rebuildPreblockedCells();
    rebuildDerivedLayers();
    rebuildPreblockedCostmap();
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
    has_start_ = true;
    return true;
  }

  void onStart(const geometry_msgs::PointStamped::ConstPtr & msg)
  {
    start_point_ = *msg;
    has_start_ = true;
    ROS_INFO("Start set to [%.3f, %.3f, %.3f] (manual)",
             msg->point.x, msg->point.y, msg->point.z);
    tryPlan();
  }

  void onInitialPose(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr & msg)
  {
    start_point_.header = msg->header;
    start_point_.point.x = msg->pose.pose.position.x;
    start_point_.point.y = msg->pose.pose.position.y;
    start_point_.point.z = msg->pose.pose.position.z;
    has_start_ = true;
    ROS_INFO("Start (from initialpose) set to [%.3f, %.3f, %.3f]",
      start_point_.point.x, start_point_.point.y, start_point_.point.z);
    tryPlan();
  }

  void onGoal(const geometry_msgs::PointStamped::ConstPtr & msg)
  {
    goal_point_ = *msg;
    has_goal_ = true;
    ROS_INFO("Goal set to [%.3f, %.3f, %.3f]", msg->point.x, msg->point.y, msg->point.z);
    if (auto_start_from_tf_ && refreshStartFromTf()) {
      ROS_INFO("Start refreshed from TF (robot %s in %s): [%.3f, %.3f, %.3f]",
               base_frame_.c_str(), frame_id_.c_str(),
               start_point_.point.x, start_point_.point.y, start_point_.point.z);
    }
    tryPlan();
  }

  void onGoalPose(const geometry_msgs::PoseStamped::ConstPtr & msg)
  {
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
    tryPlan();
  }

  // 停止导航：清除当前目标并清空 latched 的 /planned_path 与路径 marker。
  // 不清空会导致：网页刷新 / RViz 重连后仍拿到上一次导航的旧路径残留，
  // 且局部规划器会继续对旧全局路径做优化。
  void onStopNavigation(const std_msgs::Bool::ConstPtr & msg)
  {
    if (!msg || !msg->data) return;
    has_goal_ = false;
    has_goal_pose_ = false;
    publishClearedPath();
    ROS_INFO("Stop navigation received. Goal cleared and latched planned_path emptied.");
  }

  void publishClearedPath()
  {
    nav_msgs::Path empty;
    empty.header.stamp = ros::Time::now();
    empty.header.frame_id = frame_id_;
    path_pub_.publish(empty);

    visualization_msgs::Marker m;
    m.header = empty.header;
    m.ns = "geonav3d_path";
    m.id = 0;
    m.action = visualization_msgs::Marker::DELETE;
    path_marker_pub_.publish(m);
  }

  void tryPlan()
  {
    if (!map_ready_ || !has_start_ || !has_goal_ || planning_in_progress_) return;
    planning_in_progress_ = true;
    ++plan_seq_;
    const bool ok = planAndPublish();
    planning_in_progress_ = false;
    if (!ok) {
      ROS_WARN_THROTTLE(2.0, "A* planning failed.");
    } else {
      last_success_seq_ = plan_seq_;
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

  bool isInsideMetricBounds(const GridIndex & idx) const
  {
    double min_x, min_y, min_z, max_x, max_y, max_z;
    octree_->getMetricMin(min_x, min_y, min_z);
    octree_->getMetricMax(max_x, max_y, max_z);
    const auto p = gridToWorld(idx);
    return p.x() >= static_cast<float>(min_x) && p.x() <= static_cast<float>(max_x) &&
           p.y() >= static_cast<float>(min_y) && p.y() <= static_cast<float>(max_y) &&
           p.z() >= static_cast<float>(min_z) && p.z() <= static_cast<float>(max_z);
  }

  bool hasGroundSupport(const GridIndex & idx, bool strict, int xy_radius, int depth) const
  {
    if (strict) {
      GridIndex below{idx.x, idx.y, idx.z - 1};
      if (!isInsideMetricBounds(below)) return false;
      const auto p = gridToWorld(below);
      const octomap::OcTreeNode * node = octree_->search(p);
      return node && octree_->isNodeOccupied(node);
    }
    for (int dz = 1; dz <= std::max(1, depth); ++dz) {
      for (int dx = -xy_radius; dx <= xy_radius; ++dx) {
        for (int dy = -xy_radius; dy <= xy_radius; ++dy) {
          GridIndex below{idx.x + dx, idx.y + dy, idx.z - dz};
          if (!isInsideMetricBounds(below)) continue;
          const auto p = gridToWorld(below);
          const octomap::OcTreeNode * node = octree_->search(p);
          if (node && octree_->isNodeOccupied(node)) return true;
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
    const auto p = gridToWorld(idx);
    const octomap::OcTreeNode * node = octree_->search(p);
    return node && octree_->isNodeOccupied(node);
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
    if (!octree_) return;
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
    rebuildPreblockedCells();
    rebuildDerivedLayers();
    rebuildPreblockedCostmap();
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
    rebuildPreblockedCells();
    rebuildDerivedLayers();
    rebuildPreblockedCostmap();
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
    lowest_traversable_z_per_xy_.clear();
    if (!octree_) return;
    double min_x, min_y, min_z, max_x, max_y, max_z;
    octree_->getMetricMin(min_x, min_y, min_z);
    octree_->getMetricMax(max_x, max_y, max_z);
    const GridIndex min_idx = worldToGrid(min_x, min_y, min_z);
    const GridIndex max_idx = worldToGrid(max_x, max_y, max_z);
    for (int x = min_idx.x; x <= max_idx.x; ++x)
      for (int y = min_idx.y; y <= max_idx.y; ++y)
        for (int z = min_idx.z; z <= max_idx.z; ++z) {
          const GridIndex idx{x, y, z};
          if (!isInsideMetricBounds(idx) || isOccupiedCell(idx)) continue;
          if (isCellTraversable(idx)) {
            traversable_cells_.insert(idx);
            const auto key = packXY(x, y);
            auto it = lowest_traversable_z_per_xy_.find(key);
            if (it == lowest_traversable_z_per_xy_.end() || z < it->second)
              lowest_traversable_z_per_xy_[key] = z;
            if (lowest_traversable_only_) break;
          }
        }
    publishCellSetMarker(traversable_cells_, traversable_marker_pub_, "traversable_cells", 0.20F, 0.95F, 0.55F, 0.55F);
  }

  bool isCellTraversable(const GridIndex & idx) const
  {
    if (!isInsideMetricBounds(idx)) return false;
    if (!hasFootprintSupport(idx)) return false;
    for (int z = idx.z - 1; z >= 0; --z) {
      const GridIndex below_idx{idx.x, idx.y, z};
      if (isOccupiedCell(below_idx)) break;
      if (preblocked_cells_.find(below_idx) != preblocked_cells_.end()) return false;
    }
    const octomap::point3d center = gridToWorld(idx);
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
          const octomap::point3d p(
            center.x() + static_cast<float>(dx * r),
            center.y() + static_cast<float>(dy * r),
            center.z() + static_cast<float>(dz * r));
          const GridIndex nearby_idx = worldToGrid(p.x(), p.y(), p.z());
          if (preblocked_cells_.find(nearby_idx) != preblocked_cells_.end()) return false;
          const octomap::OcTreeNode * node = octree_->search(p);
          if (node && octree_->isNodeOccupied(node)) return false;
        }
    return true;
  }

  bool findNearestFreeCell(const GridIndex & seed, int radius_cells, GridIndex & out) const
  {
    if (isCellTraversable(seed)) { out = seed; return true; }
    for (int r = 1; r <= radius_cells; ++r)
      for (int dz = 0; dz <= r; ++dz)
        for (int dx = -r; dx <= r; ++dx)
          for (int dy = -r; dy <= r; ++dy) {
            if (std::max({std::abs(dx), std::abs(dy), std::abs(dz)}) != r) continue;
            GridIndex c1{seed.x + dx, seed.y + dy, seed.z + dz};
            if (isCellTraversable(c1)) { out = c1; return true; }
            if (dz > 0) {
              GridIndex c2{seed.x + dx, seed.y + dy, seed.z - dz};
              if (isCellTraversable(c2)) { out = c2; return true; }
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
    // A failed replan (including edited/no-entry maps) must revoke the old route.
    nav_msgs::Path revoke;revoke.header.frame_id=frame_id_;revoke.header.stamp=ros::Time::now();
    path_pub_.publish(revoke);
    const ros::WallTime started=ros::WallTime::now();
    const GridIndex start_raw = worldToGrid(start_point_.point.x, start_point_.point.y, start_point_.point.z);
    const GridIndex goal_raw = worldToGrid(goal_point_.point.x, goal_point_.point.y, goal_point_.point.z);
    GridIndex start = start_raw, goal = goal_raw;
    if (!findNearestFreeCell(start_raw, snap_search_radius_cells_, start)) {
      const auto p = gridToWorld(start_raw);
      ROS_ERROR("Start [%.2f,%.2f,%.2f] is occupied/out of map and no free cell within %d cells. "
                "Use '2D Pose Estimate' in RViz to click on a valid floor area.",
                p.x(), p.y(), p.z(), snap_search_radius_cells_);
      return false;
    }
    if (!findNearestFreeCell(goal_raw, snap_search_radius_cells_, goal)) {
      const auto p = gridToWorld(goal_raw);
      ROS_ERROR("Goal [%.2f,%.2f,%.2f] is occupied/out of map and no free cell within %d cells. "
                "Try clicking above the floor surface, not on it.",
                p.x(), p.y(), p.z(), snap_search_radius_cells_);
      return false;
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
    const std::vector<GridIndex> directions = make26Directions();
    int iters = 0;

    while (!open_set.empty() && iters < max_iterations_) {
      if((ros::WallTime::now()-started).toSec()*1000>planning_budget_ms_ ||
         g_score.size()>static_cast<std::size_t>(max_search_cells_)) {
        ROS_WARN("A* resource budget exceeded; previous route revoked");return false;
      }
      const QueueNode current = open_set.top();
      open_set.pop();
      ++iters;
      if (closed_set.find(current.idx) != closed_set.end()) continue;
      closed_set.insert(current.idx);
      if (current.idx == goal) {
        const auto cells = reconstructPath(came_from, current.idx);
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

  void publishPath(const std::vector<GridIndex> & cells)
  {
    nav_msgs::Path path_msg;
    path_msg.header.stamp = ros::Time::now();
    path_msg.header.frame_id = frame_id_;
    path_msg.poses.reserve(cells.size());
    visualization_msgs::Marker m;
    m.header = path_msg.header;
    m.ns = "geonav3d_path";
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
    path_pub_.publish(path_msg);
    path_marker_pub_.publish(m);
  }

  ros::NodeHandle nh_;
  std::string frame_id_, map_id_, source_world_file_;
  std::string base_frame_, base_frame_candidates_;
  double robot_radius_, preblocked_costmap_weight_;
  double support_min_ratio_{0.50};
  double max_step_{0.12};
  double max_slope_{0.45};
  double terrain_cost_weight_{0.25};
  double tf_lookup_timeout_;
  int max_iterations_, snap_search_radius_cells_;
  double planning_budget_ms_{1500};int max_search_cells_{150000};
  bool require_ground_support_, strict_direct_ground_support_;
  bool enable_terrain_edge_check_{true};
  int ground_support_xy_radius_cells_, ground_support_depth_cells_;
  bool enable_preblocked_costmap_, lowest_traversable_only_;
  bool auto_start_from_tf_, project_path_marker_to_ground_, project_path_to_ground_;
  int preblocked_costmap_radius_cells_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::unordered_map<std::int64_t, int> lowest_traversable_z_per_xy_;

  bool map_ready_, has_start_, has_goal_, has_goal_pose_;
  bool planning_in_progress_;
  std::uint64_t plan_seq_, last_success_seq_, last_octomap_hash_;
  geometry_msgs::PointStamped start_point_;
  geometry_msgs::PointStamped goal_point_;
  geometry_msgs::PoseStamped goal_pose_;
  std::shared_ptr<octomap::OcTree> octree_;
  std::unordered_set<GridIndex, GridIndexHash> traversable_cells_;
  std::unordered_set<GridIndex, GridIndexHash> preblocked_cells_;
  std::unordered_set<GridIndex, GridIndexHash> external_preblocked_cells_;
  std::unordered_set<GridIndex, GridIndexHash> no_entry_cells_;
  std::unordered_map<GridIndex, double, GridIndexHash> preblocked_costmap_;

  ros::Subscriber octomap_sub_, start_sub_, goal_sub_, goal_pose_sub_, initialpose_sub_;
  ros::Subscriber stop_navigation_sub_;
  ros::Subscriber external_preblocked_sub_, edited_occupied_sub_;
  ros::Subscriber no_entry_sub_;
  ros::Publisher path_pub_, path_marker_pub_, octomap_pub_;
  ros::Publisher preblocked_marker_pub_, traversable_marker_pub_, risk_cost_pub_;
  ros::ServiceServer get_meta_srv_, export_snapshot_srv_, reload_params_srv_;
};

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "geonav3d_path_node");
  GeoNav3DPathNode node;
  ros::spin();
  return 0;
}
