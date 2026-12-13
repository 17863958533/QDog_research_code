#include <algorithm>
#include <cmath>
#include <cctype>
#include <cstdio>
#include <limits>
#include <memory>
#include <string>
#include <vector>
#include <geonav3d_planner/safety_core.hpp>
#include <geonav3d_planner/cloud_contract.hpp>

#include <ros/ros.h>
#include <opencv2/opencv.hpp>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Path.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <std_srvs/Trigger.h>
#include <visualization_msgs/Marker.h>
#include <tf2/utils.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

class GeoNav3DController
{
public:
  GeoNav3DController()
  : pnh_("~"),
    tf_buffer_(),
    tf_listener_(tf_buffer_),
    target_index_(0),
    pose_adjusting_(false),
    goal_reached_(false),
    debug_view_disabled_(false)
  {
    pnh_.param<std::string>("path_topic", path_topic_, "/planned_path");
    pnh_.param<std::string>("start_navigation_topic", start_navigation_topic_, "/start_navigation");
    pnh_.param<std::string>("stop_navigation_topic", stop_navigation_topic_, "/stop_navigation");
    pnh_.param<std::string>("cmd_vel_topic", cmd_vel_topic_, "/cmd_vel");
    std::string extra_cmd_vel_topics_csv;
    pnh_.param<std::string>("extra_cmd_vel_topics", extra_cmd_vel_topics_csv, "");
    pnh_.param<std::string>("manual_cmd_vel_topic", manual_cmd_vel_topic_, "/web_cmd_vel");
    pnh_.param<std::string>("tracking_point_marker_topic", tracking_point_marker_topic_, "/tracking_point_marker");
    pnh_.param<std::string>("nav_status_topic", nav_status_topic_, "/navigation_status");
    pnh_.param<std::string>("nav_status_marker_topic", nav_status_marker_topic_, "/navigation_status_marker");
    pnh_.param<std::string>("local_planner_status_topic", local_planner_status_topic_,
      "/local_planner/status");
    pnh_.param<bool>("require_local_planner",require_local_planner_,false);
    pnh_.param<bool>("require_map_alignment",require_map_alignment_,false);
    pnh_.param<double>("map_alignment_timeout",map_alignment_timeout_,8.0);
    pnh_.param<double>("local_path_timeout",local_path_timeout_,0.4);
    pnh_.param<double>("pose_timeout",pose_timeout_,0.3);
    pnh_.param<double>("safety_half_length",safety_half_length_,0.4);
    pnh_.param<double>("safety_half_width",safety_half_width_,0.17);
    pnh_.param<double>("safety_margin",safety_margin_,0.035);
    pnh_.param<double>("safety_brake",safety_brake_,0.45);
    pnh_.param<double>("safety_yaw_brake",safety_yaw_brake_,1.0);
    pnh_.param<double>("safety_latency",safety_latency_,0.20);
    pnh_.param<int>("safety_max_points",safety_max_points_,6000);
    pnh_.param<double>("nav_status_marker_height", nav_status_marker_height_, 0.6);
    pnh_.param<double>("nav_status_marker_scale", nav_status_marker_scale_, 0.30);
    pnh_.param<double>("nav_status_marker_hold_sec", nav_status_marker_hold_sec_, 5.0);
    pnh_.param<std::string>("map_frame", map_frame_, "map");
    pnh_.param<std::string>("base_frame", base_frame_, "base_link");
    pnh_.param<std::string>("base_frame_candidates", base_frame_candidates_csv_,
      "base_link");
    pnh_.param<std::string>("robot_center_offset_frame", robot_center_offset_frame_, "base_link");
    pnh_.param<double>("robot_center_offset_x", robot_center_offset_x_, 0.0);
    pnh_.param<double>("robot_center_offset_y", robot_center_offset_y_, 0.0);
    pnh_.param<double>("robot_center_offset_z", robot_center_offset_z_, 0.0);
    pnh_.param<bool>("require_start_command", require_start_command_, true);
    pnh_.param<double>("control_frequency", control_frequency_, 20.0);
    pnh_.param<double>("lookahead_distance", lookahead_distance_, 0.20);
    pnh_.param<double>("tracking_point_reached_xy_tolerance", tracking_point_reached_xy_tolerance_, 0.20);
    pnh_.param<double>("tracking_point_marker_scale", tracking_point_marker_scale_, 0.28);
    pnh_.param<bool>("enable_tracking_debug_view", enable_tracking_debug_view_, true);
    pnh_.param<int>("tracking_debug_view_size_px", tracking_debug_view_size_px_, 640);
    pnh_.param<double>("tracking_debug_view_pixels_per_meter", tracking_debug_view_pixels_per_meter_, 80.0);
    pnh_.param<double>("tracking_debug_view_frequency", tracking_debug_view_frequency_, 10.0);
    pnh_.param<double>("goal_position_tolerance", goal_position_tolerance_, 0.05);
    pnh_.param<double>("goal_yaw_tolerance", goal_yaw_tolerance_, 0.10);
    pnh_.param<double>("linear_gain", linear_gain_, 1.5);
    pnh_.param<double>("lateral_gain", lateral_gain_, 1.5);
    pnh_.param<double>("heading_gain", heading_gain_, 2.5);
    pnh_.param<double>("cross_track_angular_gain", cross_track_angular_gain_, 1.0);
    pnh_.param<double>("final_yaw_gain", final_yaw_gain_, 0.5);
    pnh_.param<bool>("enable_lateral_motion", enable_lateral_motion_, true);
    pnh_.param<double>("max_linear_speed", max_linear_speed_, 0.60);
    pnh_.param<double>("max_reverse_speed", max_reverse_speed_, 0.12);
    pnh_.param<double>("max_lateral_speed", max_lateral_speed_, 0.60);
    pnh_.param<double>("max_angular_speed", max_angular_speed_, 1.50);
    pnh_.param<bool>("align_final_yaw", align_final_yaw_, true);
    pnh_.param<double>("linear_deadband", linear_deadband_, 0.05);
    pnh_.param<double>("lateral_deadband", lateral_deadband_, 0.05);
    pnh_.param<double>("angular_deadband", angular_deadband_, 0.05);

    // ---- 速度平滑器（EMA + 加速度限制；让底盘运动更丝滑） ----
    // 在「两个 cmd_vel 发布」之前插入一层平滑：控制器每个控制周期算出的目标速度
    // 不直接下发，而是写入 smoother_target_；由 smoother_timer_ 以固定高频做
    // 指数滑动平均(EMA) + 单步加速度限制后再发布到主/镜像 cmd_vel 话题。
    //   - alpha 越大越跟手（越接近原始指令），越小越平滑（响应越慢）
    //   - max_accel 限制单位时间速度变化量，抑制抖动/突跳，贴合底盘动力学
    //   - cmd_timeout：超时无新指令则目标归零（缓停），防止失联维持旧速度
    // 急停（publishZeroBurst）会绕过平滑直接连发 0，安全优先不缓降。
    pnh_.param<bool>("enable_velocity_smoother", enable_velocity_smoother_, true);
    pnh_.param<double>("smoother_rate", smoother_rate_, 50.0);
    pnh_.param<double>("smoother_alpha_linear", smoother_alpha_linear_, 0.5);
    pnh_.param<double>("smoother_alpha_angular", smoother_alpha_angular_, 0.5);
    pnh_.param<double>("smoother_max_accel_linear", smoother_max_accel_linear_, 1.5);
    pnh_.param<double>("smoother_max_accel_angular", smoother_max_accel_angular_, 3.0);
    pnh_.param<double>("smoother_cmd_timeout", smoother_cmd_timeout_, 0.3);
    smoother_alpha_linear_ = clamp(smoother_alpha_linear_, 0.01, 1.0);
    smoother_alpha_angular_ = clamp(smoother_alpha_angular_, 0.01, 1.0);
    if (smoother_rate_ < 1.0) smoother_rate_ = 1.0;
    if (smoother_max_accel_linear_ <= 0.0) smoother_max_accel_linear_ = 1e6;
    if (smoother_max_accel_angular_ <= 0.0) smoother_max_accel_angular_ = 1e6;

    // ---- 局部安全速度过滤器（local safety velocity filter） ----
    pnh_.param<bool>("enable_local_obstacle_check", enable_local_obstacle_check_, false);
    pnh_.param<std::string>("local_obstacle_cloud_topic", local_obstacle_cloud_topic_, "/cloud_registered");
    pnh_.param<double>("local_check_x_max", local_check_x_max_, 1.20);
    pnh_.param<double>("local_check_z_min", local_check_z_min_, 0.05);
    pnh_.param<double>("local_check_z_max", local_check_z_max_, 1.50);
    pnh_.param<double>("local_max_cloud_age_sec", local_max_cloud_age_sec_, 0.5);
    if(safety_max_points_<100||safety_max_points_>50000||safety_brake_<=0||safety_yaw_brake_<=0||
       safety_half_length_<=0||safety_half_width_<=0||safety_margin_<0||safety_latency_<0||safety_latency_>1||
       max_linear_speed_<=0||max_linear_speed_>2||max_angular_speed_<=0||max_angular_speed_>3||
       local_path_timeout_<=0||local_path_timeout_>2||local_max_cloud_age_sec_<=0||local_max_cloud_age_sec_>2)
      throw std::runtime_error("invalid controller safety/resource parameters");

    ros::NodeHandle gnh;
    alignment_sub_=gnh.subscribe<nav_msgs::Odometry>("/map_to_odom",1,
      [this](const nav_msgs::Odometry::ConstPtr& msg) {
        const auto& p=msg->pose.pose.position;const auto& q=msg->pose.pose.orientation;
        const double norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
        if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)||!std::isfinite(norm)||std::abs(norm-1)>.05)return;
        alignment_stamp_=msg->header.stamp;alignment_wall_=ros::WallTime::now();
      });
    cancel_global_pub_=gnh.advertise<std_msgs::Bool>(stop_navigation_topic_,1);
    if(require_local_planner_)global_epoch_sub_=gnh.subscribe<nav_msgs::Path>("/planned_path",1,
      [this](const nav_msgs::Path::ConstPtr& path) {
        if(!path->poses.empty() && path->header.stamp>hold_stamp_)autonomy_hold_=false;
      });
    path_sub_ = gnh.subscribe(path_topic_, 1, &GeoNav3DController::onPath, this);
    start_navigation_sub_ = gnh.subscribe(start_navigation_topic_, 10,
      &GeoNav3DController::onStartNavigation, this);
    stop_navigation_sub_ = gnh.subscribe(stop_navigation_topic_, 10,
      &GeoNav3DController::onStopNavigation, this);
    manual_cmd_sub_ = gnh.subscribe(manual_cmd_vel_topic_, 10,
      &GeoNav3DController::onManualCmdVel, this);
    local_planner_status_sub_ = gnh.subscribe(
      local_planner_status_topic_, 1, &GeoNav3DController::onLocalPlannerStatus, this);

    if (enable_local_obstacle_check_) {
      obstacle_cloud_sub_ = gnh.subscribe(
        local_obstacle_cloud_topic_, 1, &GeoNav3DController::onObstacleCloud, this);
      ROS_INFO(
        "[safety] swept braking footprint: cloud=%s half_body=%.2fx%.2f margin=%.3f "
        "range=%.2f points=%d max_age=%.2f",
        local_obstacle_cloud_topic_.c_str(),safety_half_length_,safety_half_width_,safety_margin_,
        local_check_x_max_,safety_max_points_,local_max_cloud_age_sec_);
    }

    cmd_pub_ = gnh.advertise<geometry_msgs::Twist>(cmd_vel_topic_, 10);
    for (const auto & topic : splitCsv(extra_cmd_vel_topics_csv)) {
      if (topic == cmd_vel_topic_) {
        continue;
      }
      cmd_extra_pubs_.push_back(gnh.advertise<geometry_msgs::Twist>(topic, 10));
      cmd_extra_topic_names_.push_back(topic);
    }
    tracking_marker_pub_ = gnh.advertise<visualization_msgs::Marker>(
      tracking_point_marker_topic_, 1, true);
    nav_status_pub_ = gnh.advertise<std_msgs::String>(nav_status_topic_, 10, true);
    nav_status_marker_pub_ = gnh.advertise<visualization_msgs::Marker>(
      nav_status_marker_topic_, 1, true);
    reload_params_srv_ = pnh_.advertiseService(
      "reload_params", &GeoNav3DController::handleReloadParams, this);

    const double ctrl_freq = std::max(1.0, control_frequency_);
    control_timer_ = gnh.createTimer(
      ros::Duration(1.0 / ctrl_freq), &GeoNav3DController::onControlTimer, this);
    const double dbg_freq = std::max(1.0, tracking_debug_view_frequency_);
    debug_view_timer_ = gnh.createTimer(
      ros::Duration(1.0 / dbg_freq), &GeoNav3DController::renderTrackingDebugView, this);

    if (enable_velocity_smoother_) {
      const double sm_freq = std::max(1.0, smoother_rate_);
      smoother_timer_ = gnh.createTimer(
        ros::Duration(1.0 / sm_freq), &GeoNav3DController::onSmootherTimer, this);
      ROS_INFO(
        "[smoother] velocity smoother ON: rate=%.1fHz alpha(v=%.2f,w=%.2f) "
        "max_accel(v=%.2f,w=%.2f) timeout=%.2fs",
        smoother_rate_, smoother_alpha_linear_, smoother_alpha_angular_,
        smoother_max_accel_linear_, smoother_max_accel_angular_, smoother_cmd_timeout_);
    } else {
      ROS_INFO("[smoother] velocity smoother OFF (publishing raw cmd_vel directly).");
    }

    publishNavStatus("idle", "Controller online. Waiting for a planned path.");

    std::string extra_cmd_vel_log;
    for (std::size_t i = 0; i < cmd_extra_topic_names_.size(); ++i) {
      if (i > 0) {
        extra_cmd_vel_log += ", ";
      }
      extra_cmd_vel_log += cmd_extra_topic_names_[i];
    }
    if (extra_cmd_vel_log.empty()) {
      extra_cmd_vel_log = "(none)";
    }
    ROS_INFO(
      "geonav3d_controller started. path=%s start_navigation=%s stop_navigation=%s cmd_vel=%s "
      "extra_cmd_vel=%s manual_cmd_vel=%s tracking_marker=%s nav_status=%s map_frame=%s "
      "base_frame=%s require_start_command=%s",
      path_topic_.c_str(), start_navigation_topic_.c_str(), stop_navigation_topic_.c_str(),
      cmd_vel_topic_.c_str(), extra_cmd_vel_log.c_str(), manual_cmd_vel_topic_.c_str(),
      tracking_point_marker_topic_.c_str(), nav_status_topic_.c_str(), map_frame_.c_str(),
      base_frame_.c_str(), require_start_command_ ? "true" : "false");
  }

private:
  bool handleReloadParams(std_srvs::Trigger::Request & /*req*/,
                          std_srvs::Trigger::Response & res)
  {
    const std::string old_map_frame = map_frame_;
    const std::string old_base_frame = base_frame_;
    const std::string old_candidates = base_frame_candidates_csv_;
    const std::string old_offset_frame = robot_center_offset_frame_;
    const double old_offset_x = robot_center_offset_x_;
    const double old_offset_y = robot_center_offset_y_;
    const double old_offset_z = robot_center_offset_z_;
    const double old_lookahead = lookahead_distance_;
    const double old_pose_timeout = pose_timeout_;
    const double old_local_path_timeout = local_path_timeout_;
    const double old_max_linear = max_linear_speed_;
    const double old_max_reverse = max_reverse_speed_;
    const double old_max_lateral = max_lateral_speed_;
    const double old_max_angular = max_angular_speed_;
    const bool old_enable_lateral = enable_lateral_motion_;
    const double old_safety_length = safety_half_length_;
    const double old_safety_width = safety_half_width_;
    const double old_safety_margin = safety_margin_;
    const double old_safety_brake = safety_brake_;
    const double old_safety_latency = safety_latency_;

    pnh_.param<std::string>("map_frame", map_frame_, map_frame_);
    pnh_.param<std::string>("base_frame", base_frame_, base_frame_);
    pnh_.param<std::string>("base_frame_candidates", base_frame_candidates_csv_, base_frame_candidates_csv_);
    pnh_.param<std::string>("robot_center_offset_frame", robot_center_offset_frame_, robot_center_offset_frame_);
    pnh_.param<double>("robot_center_offset_x", robot_center_offset_x_, robot_center_offset_x_);
    pnh_.param<double>("robot_center_offset_y", robot_center_offset_y_, robot_center_offset_y_);
    pnh_.param<double>("robot_center_offset_z", robot_center_offset_z_, robot_center_offset_z_);
    pnh_.param<double>("lookahead_distance", lookahead_distance_, lookahead_distance_);
    pnh_.param<double>("pose_timeout", pose_timeout_, pose_timeout_);
    pnh_.param<double>("local_path_timeout", local_path_timeout_, local_path_timeout_);
    pnh_.param<double>("max_linear_speed", max_linear_speed_, max_linear_speed_);
    pnh_.param<double>("max_reverse_speed", max_reverse_speed_, max_reverse_speed_);
    pnh_.param<double>("max_lateral_speed", max_lateral_speed_, max_lateral_speed_);
    pnh_.param<double>("max_angular_speed", max_angular_speed_, max_angular_speed_);
    pnh_.param<bool>("enable_lateral_motion", enable_lateral_motion_, enable_lateral_motion_);
    pnh_.param<double>("safety_half_length", safety_half_length_, safety_half_length_);
    pnh_.param<double>("safety_half_width", safety_half_width_, safety_half_width_);
    pnh_.param<double>("safety_margin", safety_margin_, safety_margin_);
    pnh_.param<double>("safety_brake", safety_brake_, safety_brake_);
    pnh_.param<double>("safety_latency", safety_latency_, safety_latency_);

    const bool valid =
      !map_frame_.empty() && !base_frame_.empty() &&
      std::isfinite(robot_center_offset_x_) && std::isfinite(robot_center_offset_y_) &&
      std::isfinite(robot_center_offset_z_) && std::abs(robot_center_offset_x_) < 2.0 &&
      std::abs(robot_center_offset_y_) < 2.0 && std::abs(robot_center_offset_z_) < 2.0 &&
      std::isfinite(lookahead_distance_) && lookahead_distance_ > 0.05 && lookahead_distance_ <= 5.0 &&
      std::isfinite(pose_timeout_) && pose_timeout_ > 0.0 && pose_timeout_ <= 5.0 &&
      std::isfinite(local_path_timeout_) && local_path_timeout_ > 0.0 && local_path_timeout_ <= 5.0 &&
      std::isfinite(max_linear_speed_) && max_linear_speed_ > 0.0 && max_linear_speed_ <= 2.0 &&
      std::isfinite(max_reverse_speed_) && max_reverse_speed_ >= 0.0 && max_reverse_speed_ <= 1.0 &&
      std::isfinite(max_lateral_speed_) && max_lateral_speed_ >= 0.0 && max_lateral_speed_ <= 2.0 &&
      std::isfinite(max_angular_speed_) && max_angular_speed_ > 0.0 && max_angular_speed_ <= 4.0 &&
      std::isfinite(safety_half_length_) && safety_half_length_ > 0.1 && safety_half_length_ <= 2.0 &&
      std::isfinite(safety_half_width_) && safety_half_width_ > 0.1 && safety_half_width_ <= 2.0 &&
      std::isfinite(safety_margin_) && safety_margin_ >= 0.0 && safety_margin_ <= 1.0 &&
      std::isfinite(safety_brake_) && safety_brake_ > 0.05 && safety_brake_ <= 5.0 &&
      std::isfinite(safety_latency_) && safety_latency_ >= 0.0 && safety_latency_ <= 1.0;
    if (!valid) {
      map_frame_ = old_map_frame; base_frame_ = old_base_frame;
      base_frame_candidates_csv_ = old_candidates; robot_center_offset_frame_ = old_offset_frame;
      robot_center_offset_x_ = old_offset_x; robot_center_offset_y_ = old_offset_y;
      robot_center_offset_z_ = old_offset_z; lookahead_distance_ = old_lookahead;
      pose_timeout_ = old_pose_timeout; local_path_timeout_ = old_local_path_timeout;
      max_linear_speed_ = old_max_linear; max_reverse_speed_ = old_max_reverse;
      max_lateral_speed_ = old_max_lateral; max_angular_speed_ = old_max_angular;
      enable_lateral_motion_ = old_enable_lateral;
      safety_half_length_ = old_safety_length; safety_half_width_ = old_safety_width;
      safety_margin_ = old_safety_margin; safety_brake_ = old_safety_brake;
      safety_latency_ = old_safety_latency;
      res.success = false;
      res.message = "rejected unsafe controller/TF parameters; previous values remain active";
      ROS_ERROR("[controller] rejected live parameter reload");
      return true;
    }
    res.success = true;
    res.message = "controller TF, footprint and speed parameters reloaded";
    ROS_WARN("[controller] live parameters reloaded: map=%s base=%s vmax=%.2fm/s",
      map_frame_.c_str(), base_frame_.c_str(), max_linear_speed_);
    return true;
  }

  void onPath(const nav_msgs::Path::ConstPtr & msg)
  {
    if(!require_local_planner_ && msg->header.stamp>hold_stamp_)autonomy_hold_=false;
    if(autonomy_hold_ && !msg->poses.empty())return;
    last_path_stamp_=msg->header.stamp;last_path_wall_=ros::WallTime::now();
    if(msg->poses.size()>20000 || (!msg->poses.empty() && msg->header.frame_id!=map_frame_)) {
      stopNavigation("Invalid path frame/size");return;
    }
    for(const auto& p:msg->poses) if(!std::isfinite(p.pose.position.x)||!std::isfinite(p.pose.position.y)||
       !std::isfinite(p.pose.position.z)) {stopNavigation("Invalid path coordinates");return;}
    if (msg->poses.empty()) {
      pending_plan_.clear();
      clearActivePlan();
      publishZeroBurst();
      publishNavStatus(require_local_planner_?"waiting_obstacle":"idle", "Waiting for a validated path.");
      ROS_WARN("Received empty planned_path.");
      return;
    }

    // 已完成目标的路径抑制：启用局部规划器时，它在到达后仍以 ~15Hz 持续
    // 重发指向同一终点的路径。若不抑制，控制器会在 goal_reached 与
    // navigating 之间高频抖动——waypoint_follower 以 5Hz 轮询状态，可能
    // 错过转瞬即逝的 goal_reached，多点巡航会卡死/超时在已到达的航点上。
    // 抑制条件：终点与刚完成的目标一致 且 机器人仍停在该目标附近。
    // 状态话题为 latched，goal_reached 保持为最后状态，下游不会丢失。
    // 新目标（终点不同）、显式 /start_navigation、或机器人被挪走都会解除抑制。
    if (shouldHoldCompletedGoal(msg->poses)) {
      ROS_DEBUG_THROTTLE(5.0,
        "Ignoring re-published path to the just-completed goal (holding goal_reached).");
      return;
    }

    if (require_start_command_) {
      pending_plan_ = msg->poses;
      clearActivePlan();
      publishCmd(geometry_msgs::Twist());
      publishNavStatus("awaiting_confirm",
        "Path ready with " + std::to_string(pending_plan_.size()) +
        " waypoints. Send /start_navigation to begin.");
      ROS_INFO("Received planned_path with %zu poses. Waiting for /start_navigation confirmation.",
        pending_plan_.size());
      return;
    }

    activatePlan(msg->poses);
  }

  void onStartNavigation(const std_msgs::Bool::ConstPtr & msg)
  {
    if (!msg->data) {
      stopNavigation("Navigation start denied/cancelled. Holding position.");
      return;
    }

    // 显式的开始确认 = 用户想走：解除同目标抑制，允许重新导航到同一目标。
    autonomy_hold_=false;
    goal_hold_reason_ = GoalHoldReason::kNone;

    if (pending_plan_.empty()) {
      ROS_WARN("Start navigation requested, but no pending planned_path is available.");
      return;
    }

    try {
      activatePlan(pending_plan_);
      pending_plan_.clear();
    } catch (const std::exception & ex) {
      stopNavigation("Start navigation failed. Holding position.");
      ROS_ERROR("Start navigation exception: %s", ex.what());
    }
  }

  void onStopNavigation(const std_msgs::Bool::ConstPtr & msg)
  {
    if (!msg->data) {
      return;
    }
    autonomy_hold_=true;hold_stamp_=ros::Time::now();
    stopNavigation("Stop navigation requested. Path tracking aborted and zero velocity sent.");
  }

  void onLocalPlannerStatus(const std_msgs::String::ConstPtr & msg)
  {
    if (!msg) return;
    if(!require_local_planner_)return;
    last_planner_wall_=ros::WallTime::now();
    const bool waiting = (msg->data != "tracking");
    if (waiting == local_planner_paused_) return;
    local_planner_paused_ = waiting;
    if (waiting) {
      publishZeroBurst();
      publishNavStatus("waiting_obstacle",
        "Local planner: "+msg->data);
      ROS_WARN_THROTTLE(2.0,
        "[controller] local planner waiting_obstacle — zero velocity until path clears.");
    } else if (isNavigationActive() && alignmentFresh()) {
      publishNavStatus("navigating", "Local planner resumed. Continuing path tracking.");
    }
  }

  void onManualCmdVel(const geometry_msgs::Twist::ConstPtr & msg)
  {
    autonomy_command_=false;
    if (isNavigationActive() && isNonZeroTwist(*msg)) {
      autonomy_hold_=true;hold_stamp_=ros::Time::now();
      std_msgs::Bool cancel;cancel.data=true;cancel_global_pub_.publish(cancel);
      pending_plan_.clear();
      clearActivePlan();
      ROS_INFO(
        "Manual web velocity received while navigating. Path tracking aborted without zero burst.");
    } else if (isNavigationActive()) {
      return;
    }

    publishCmd(*msg);
  }

  void activatePlan(const std::vector<geometry_msgs::PoseStamped> & plan)
  {
    goal_hold_reason_ = GoalHoldReason::kNone;
    global_plan_ = plan;
    target_index_ = findInitialTargetIndex3D();
    pose_adjusting_ = false;
    goal_reached_ = global_plan_.empty();
    publishTrackingPointMarker();
    if(alignmentFresh() && plannerFresh() && !local_planner_paused_)
      publishNavStatus("navigating", "Tracking validated local path.");
    ROS_INFO_THROTTLE(5.0,"Navigation execution started with %zu poses. initial_target_index=%d",
      global_plan_.size(), target_index_);
  }

  void clearActivePlan()
  {
    global_plan_.clear();
    target_index_ = 0;
    pose_adjusting_ = false;
    goal_reached_ = true;
    clearTrackingPointMarker();
  }

  void stopNavigation(const char * log_message)
  {
    pending_plan_.clear();
    clearActivePlan();
    publishZeroBurst();
    publishNavStatus("stopped", log_message);
    ROS_INFO("%s", log_message);
  }

  bool isNavigationActive() const
  {
    return !global_plan_.empty() && !goal_reached_;
  }

  static bool isNonZeroTwist(const geometry_msgs::Twist & twist)
  {
    constexpr double epsilon = 1.0e-6;
    return std::abs(twist.linear.x) > epsilon ||
           std::abs(twist.linear.y) > epsilon ||
           std::abs(twist.linear.z) > epsilon ||
           std::abs(twist.angular.x) > epsilon ||
           std::abs(twist.angular.y) > epsilon ||
           std::abs(twist.angular.z) > epsilon;
  }

  void publishZeroBurst()
  {
    // 立即急停：复位平滑器状态并直接连发 0，绕过 EMA/加速度限制（安全优先，不缓降）。
    smoother_target_ = geometry_msgs::Twist();
    smoother_smoothed_ = geometry_msgs::Twist();
    smoother_active_ = false;
    smoother_zero_ticks_ = 0;
    const auto zero = geometry_msgs::Twist();
    for (int i = 0; i < 5; ++i) {
      rawPublish(zero);
    }
  }

  void onControlTimer(const ros::TimerEvent &)
  {
    try {
      onControlTimerImpl();
    } catch (const std::exception & ex) {
      stopNavigation("Control loop exception. Path tracking aborted.");
      ROS_ERROR("Control loop exception: %s", ex.what());
    }
    // Keep the floating status text anchored above the robot as it moves.
    // We also keep republishing the "goal_reached" tag for a short hold window
    // so the user has a clear visual confirmation even if the controller goes
    // idle within one tick.
    const double hold = std::max(0.5, nav_status_marker_hold_sec_);
    const bool within_hold =
      !last_nav_status_code_.empty() &&
      (ros::Time::now() - last_nav_status_stamp_).toSec() < hold;
    if (within_hold || isNavigationActive()) {
      publishNavStatusMarker();
    }
  }

  void onControlTimerImpl()
  {
    if (global_plan_.empty()) {
      return;
    }

    autonomy_command_=true;
    RobotPose2D current_pose;
    if(!lookupRobotPose2D(current_pose)) {publishZeroBurst();publishNavStatus("waiting_obstacle","Robot pose stale or missing.");return;}
    if (local_planner_paused_ || !plannerFresh() || !alignmentFresh()) {
      publishZeroBurst();
      publishNavStatus("waiting_obstacle",alignmentFresh()?"Local planner/path heartbeat missing or blocked.":"Map alignment missing or stale; relocalize before navigating.");
      publishTrackingPointMarker();
      publishNavStatusMarker();
      return;
    }

    // Always refresh the tracking sphere position once per tick so RViz stays
    // visually in sync with the live target. (Previously the sphere was only
    // republished when target_index_ advanced, which made a "stalled" advance
    // look like a frozen sphere even though the loop was still alive.)
    publishTrackingPointMarker();

    if (pose_adjusting_) {
      geometry_msgs::PoseStamped final_pose_base;
      if (!transformToBase(global_plan_.back(), final_pose_base)) {
        return;
      }
      trackFinalPose(final_pose_base, global_plan_.back());
      return;
    }

    TrackingTarget target;
    if (!selectTrackingTarget(target)) {
      return;
    }

    if (isFinalTrackingPointReached(target)) {
      pose_adjusting_ = true;
      ROS_INFO_THROTTLE(2.0,"Final tracking point reached. Switching to final yaw adjustment.");
      geometry_msgs::PoseStamped final_pose_base;
      if (!transformToBase(global_plan_.back(), final_pose_base)) {
        return;
      }
      trackFinalPose(final_pose_base, global_plan_.back());
      return;
    }

    geometry_msgs::Twist cmd_vel;
    const double heading_error = std::atan2(target.base_y, std::max(1.0e-6, target.base_x));
    cmd_vel.linear.x = clamp(
      target.base_x * linear_gain_, -max_linear_speed_, max_linear_speed_);
    if (enable_lateral_motion_) {
      cmd_vel.linear.y = clamp(
        target.base_y * lateral_gain_, -max_lateral_speed_, max_lateral_speed_);
    } else {
      cmd_vel.linear.y = 0.0;
    }
    cmd_vel.angular.z = clamp(
      heading_error * heading_gain_ + target.base_y * cross_track_angular_gain_,
      -max_angular_speed_, max_angular_speed_);
    cmd_vel.linear.x = applyDeadband(cmd_vel.linear.x, linear_deadband_);
    cmd_vel.linear.y = applyDeadband(cmd_vel.linear.y, lateral_deadband_);
    cmd_vel.angular.z = applyDeadband(cmd_vel.angular.z, angular_deadband_);
    ROS_INFO_THROTTLE(1.0,
      "Track target in %s: idx=%d/%zu base=(%.3f,%.3f) head_err=%.3f cmd=(%.3f, %.3f, %.3f)",
      base_frame_.c_str(),
      target_index_, global_plan_.size(),
      target.base_x, target.base_y, heading_error,
      cmd_vel.linear.x, cmd_vel.linear.y, cmd_vel.angular.z);
    publishCmd(cmd_vel);
  }

  struct RobotPose2D
  {
    double x;
    double y;
    double z;
    double yaw;
  };

  struct TrackingTarget
  {
    double base_x;
    double base_y;
  };

  bool isFinalTrackingPointReached(const TrackingTarget & target) const
  {
    if (global_plan_.empty() || target_index_ != static_cast<int>(global_plan_.size()) - 1) {
      return false;
    }
    // The target IS the last waypoint and the robot is close enough in XY
    // for us to start the final yaw-alignment phase. This is independent of
    // the looser `tracking_point_reached_xy_tolerance_` used to advance the
    // lookahead during the rest of the path -- we want the final-phase
    // switch to be slightly tighter than the lookahead radius so the
    // controller doesn't ping-pong between modes.
    const double target_xy_dist = std::hypot(target.base_x, target.base_y);
    const double switch_radius = std::max(
      goal_position_tolerance_ * 2.0, tracking_point_reached_xy_tolerance_);
    return target_xy_dist < switch_radius;
  }

  // Find the path waypoint that is closest (in XY) to the robot. Used as the
  // anchor for the Pure-Pursuit lookahead.
  int findNearestPlanIndexXY(const RobotPose2D & robot_pose) const
  {
    int nearest_index = 0;
    double nearest_dist_sq = std::numeric_limits<double>::max();
    for (std::size_t i = 0; i < global_plan_.size(); ++i) {
      const auto & point = global_plan_[i].pose.position;
      const double dx = point.x - robot_pose.x;
      const double dy = point.y - robot_pose.y;
      const double dist_sq = dx * dx + dy * dy;
      if (dist_sq < nearest_dist_sq) {
        nearest_dist_sq = dist_sq;
        nearest_index = static_cast<int>(i);
      }
    }
    return nearest_index;
  }

  // Walk forward along the path from `from_index` accumulating XY arc length
  // until we cover at least `lookahead_distance_`. This is the standard
  // Pure-Pursuit lookahead point selection. Crucially it does NOT require the
  // robot to come within any radius of any specific waypoint -- so a user
  // hand-carrying the robot along a noisy path will still see the lookahead
  // advance smoothly, instead of stalling at the first off-path segment.
  int findLookaheadIndex(const RobotPose2D & robot_pose, int from_index) const
  {
    const int last = static_cast<int>(global_plan_.size()) - 1;
    if (last <= 0) return std::max(0, last);
    int target = std::min(std::max(0, from_index), last);

    // Start the arc-length budget from the robot's projection onto the
    // current segment, not from the waypoint itself. This makes the lookahead
    // distance feel like a real metric distance to the robot, especially
    // when the robot has already passed the nearest waypoint.
    const auto & p0 = global_plan_[static_cast<std::size_t>(target)].pose.position;
    double acc = std::hypot(p0.x - robot_pose.x, p0.y - robot_pose.y);

    for (int i = target + 1; i <= last; ++i) {
      const auto & p_prev = global_plan_[static_cast<std::size_t>(i - 1)].pose.position;
      const auto & p = global_plan_[static_cast<std::size_t>(i)].pose.position;
      acc += std::hypot(p.x - p_prev.x, p.y - p_prev.y);
      target = i;
      if (acc >= lookahead_distance_) break;
    }
    return target;
  }

  int findInitialTargetIndex3D()
  {
    if (global_plan_.empty()) {
      return 0;
    }
    RobotPose2D robot_pose;
    if (!lookupRobotPose2D(robot_pose)) {
      ROS_WARN("Failed to get robot pose. Start tracking from path index 0.");
      return 0;
    }
    const int nearest = findNearestPlanIndexXY(robot_pose);
    return findLookaheadIndex(robot_pose, nearest);
  }

  bool selectTrackingTarget(TrackingTarget & target)
  {
    if (global_plan_.empty()) {
      return false;
    }

    RobotPose2D robot_pose;
    if (!lookupRobotPose2D(robot_pose)) {
      return false;
    }

    // Pure-Pursuit lookahead: anchor to the path point closest to the robot,
    // then walk forward `lookahead_distance_` along the path. target_index_
    // is therefore monotonically non-decreasing (we never let it slip back
    // even if the robot temporarily drifts off-path).
    const int nearest = findNearestPlanIndexXY(robot_pose);
    int desired = findLookaheadIndex(robot_pose, nearest);
    if (desired < target_index_) desired = target_index_;
    if (desired != target_index_) {
      target_index_ = desired;
      // Marker is also republished by onControlTimerImpl every tick, but we
      // publish here too so an external one-shot consumer sees the change
      // even if it polls between control ticks.
      publishTrackingPointMarker();
    }

    const auto & target_point =
      global_plan_[static_cast<std::size_t>(target_index_)].pose.position;
    const double dx_map = target_point.x - robot_pose.x;
    const double dy_map = target_point.y - robot_pose.y;
    const double cos_yaw = std::cos(robot_pose.yaw);
    const double sin_yaw = std::sin(robot_pose.yaw);
    target.base_x = cos_yaw * dx_map + sin_yaw * dy_map;
    target.base_y = -sin_yaw * dx_map + cos_yaw * dy_map;

    // One-second diagnostic line. Useful when remote-debugging "sphere stuck"
    // complaints: shows the live robot XY, the chosen target index, residual
    // arc length to the final waypoint and the local target offset in
    // base_frame coordinates.
    if (!global_plan_.empty()) {
      const auto & last_p = global_plan_.back().pose.position;
      const double xy_to_goal = std::hypot(last_p.x - robot_pose.x, last_p.y - robot_pose.y);
      ROS_INFO_THROTTLE(1.0,
        "Tracking: robot=(%.2f,%.2f,yaw=%.2f) target_idx=%d/%zu nearest=%d "
        "target_xy=%.3f xy_to_goal=%.3f",
        robot_pose.x, robot_pose.y, robot_pose.yaw,
        target_index_, global_plan_.size(), nearest,
        std::hypot(target.base_x, target.base_y), xy_to_goal);
    }
    return true;
  }

  bool lookupRobotPose2D(RobotPose2D & robot_pose)
  {
    std::string last_error;
    for (const auto & base_frame : getBaseFrameCandidates()) {
      try {
        const auto tf = tf_buffer_.lookupTransform(
          map_frame_, base_frame, ros::Time(0), ros::Duration(0.05));
        if(!tf.header.stamp.isZero()&&!geonav3d::fresh(ros::Time::now().toSec(),tf.header.stamp.toSec(),pose_timeout_))continue;
        if (active_base_frame_ != base_frame) {
          active_base_frame_ = base_frame;
          ROS_INFO("Using robot base frame for tracking: %s", base_frame.c_str());
        }
        robot_pose.x = tf.transform.translation.x;
        robot_pose.y = tf.transform.translation.y;
        robot_pose.z = tf.transform.translation.z;
        robot_pose.yaw = tf2::getYaw(tf.transform.rotation);
        applyRobotCenterOffset(base_frame, robot_pose);
        return true;
      } catch (const tf2::TransformException & ex) {
        last_error = ex.what();
      }
    }

    ROS_WARN_THROTTLE(2.0,
      "Lookup robot pose from %s failed for all base_frame candidates. Last error: %s",
      map_frame_.c_str(), last_error.c_str());
    return false;
  }

  double xyDistanceToPlanPoint(const RobotPose2D & robot_pose, int index) const
  {
    const auto & point = global_plan_[static_cast<std::size_t>(index)].pose.position;
    const double dx = point.x - robot_pose.x;
    const double dy = point.y - robot_pose.y;
    return std::sqrt(dx * dx + dy * dy);
  }

  void publishTrackingPointMarker()
  {
    if (global_plan_.empty()) {
      clearTrackingPointMarker();
      return;
    }

    visualization_msgs::Marker marker;
    marker.header.frame_id = map_frame_;
    marker.header.stamp = ros::Time::now();
    marker.ns = "geonav3d_tracking_point";
    marker.id = 0;
    marker.type = visualization_msgs::Marker::SPHERE;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose = global_plan_[static_cast<std::size_t>(target_index_)].pose;
    marker.scale.x = tracking_point_marker_scale_;
    marker.scale.y = tracking_point_marker_scale_;
    marker.scale.z = tracking_point_marker_scale_;
    marker.color.r = 0.1f;
    marker.color.g = 0.65f;
    marker.color.b = 1.0f;
    marker.color.a = 0.95f;
    tracking_marker_pub_.publish(marker);
  }

  void clearTrackingPointMarker()
  {
    visualization_msgs::Marker marker;
    marker.header.frame_id = map_frame_;
    marker.header.stamp = ros::Time::now();
    marker.ns = "geonav3d_tracking_point";
    marker.id = 0;
    marker.action = visualization_msgs::Marker::DELETE;
    tracking_marker_pub_.publish(marker);
  }

  // Publish a structured status update for downstream UIs (RViz, Web, rqt).
  //
  // The std_msgs/String payload uses "code: message" so consumers can parse a
  // stable token (idle / awaiting_confirm / navigating / goal_reached / stopped)
  // while humans see the descriptive tail. A floating 3D TEXT_VIEW_FACING
  // marker mirrors the same status above the robot in RViz so the user gets
  // an at-a-glance confirmation that the goal was reached without scraping
  // the controller stdout.
  void publishNavStatus(const std::string & code, const std::string & message)
  {
    last_nav_status_code_ = code;
    last_nav_status_message_ = message;
    last_nav_status_stamp_ = ros::Time::now();

    std_msgs::String s;
    s.data = code + ": " + message;
    nav_status_pub_.publish(s);

    publishNavStatusMarker();
  }

  void publishNavStatusMarker()
  {
    visualization_msgs::Marker marker;
    marker.header.stamp = ros::Time::now();
    marker.ns = "geonav3d_nav_status";
    marker.id = 0;
    marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
    marker.scale.z = nav_status_marker_scale_;
    marker.color.a = 1.0f;

    // Color encodes the status. We keep the goal-reached event distinctly
    // green and use orange for the "XY reached, waiting on yaw" hand-off so
    // the user gets a clear visual cue even before the precise yaw lock.
    if (last_nav_status_code_ == "goal_reached") {
      marker.color.r = 0.05f; marker.color.g = 0.85f; marker.color.b = 0.25f;
    } else if (last_nav_status_code_ == "goal_xy_reached") {
      marker.color.r = 0.95f; marker.color.g = 0.55f; marker.color.b = 0.10f;
    } else if (last_nav_status_code_ == "navigating") {
      marker.color.r = 0.10f; marker.color.g = 0.65f; marker.color.b = 1.00f;
    } else if (last_nav_status_code_ == "awaiting_confirm") {
      marker.color.r = 1.00f; marker.color.g = 0.70f; marker.color.b = 0.15f;
    } else if (last_nav_status_code_ == "stopped") {
      marker.color.r = 0.95f; marker.color.g = 0.30f; marker.color.b = 0.30f;
    } else {  // idle and anything unknown
      marker.color.r = 0.70f; marker.color.g = 0.70f; marker.color.b = 0.70f;
    }

    // Pure-ASCII labels because RViz's default OGL font has no CJK glyphs;
    // earlier Chinese tags rendered as empty `[ ]` boxes. The Chinese
    // counterpart is appended on the next line in case the user enables a
    // CJK-capable font in RViz (it's still readable plain text otherwise).
    static const std::unordered_map<std::string, std::string> code_labels = {
      {"idle",             "[IDLE]"},
      {"awaiting_confirm", "[WAIT]"},
      {"navigating",       "[NAV ]"},
      {"goal_xy_reached",  "[NEAR]"},
      {"goal_reached",     "[GOAL]"},
      {"stopped",          "[STOP]"},
    };
    static const std::unordered_map<std::string, std::string> code_cn = {
      {"idle",             "(idle 闲置)"},
      {"awaiting_confirm", "(awaiting confirm 待确认)"},
      {"navigating",       "(navigating 导航中)"},
      {"goal_xy_reached",  "(at goal XY 已到达位置, 对齐航向中)"},
      {"goal_reached",     "(goal reached 已到达目标)"},
      {"stopped",          "(stopped 已停止)"},
    };
    auto it = code_labels.find(last_nav_status_code_);
    const std::string label = it != code_labels.end() ? it->second : ("[" + last_nav_status_code_ + "]");
    auto it_cn = code_cn.find(last_nav_status_code_);
    const std::string cn = it_cn != code_cn.end() ? (" " + it_cn->second) : "";
    marker.text = label + cn + "\n" + last_nav_status_message_;

    // Anchor the text above the robot when TF is available; fall back to the
    // map origin so the marker is still visible even before localisation.
    RobotPose2D robot_pose;
    if (lookupRobotPose2D(robot_pose)) {
      marker.header.frame_id = map_frame_;
      marker.pose.position.x = robot_pose.x;
      marker.pose.position.y = robot_pose.y;
      marker.pose.position.z = nav_status_marker_height_;
    } else {
      marker.header.frame_id = map_frame_;
      marker.pose.position.x = 0.0;
      marker.pose.position.y = 0.0;
      marker.pose.position.z = nav_status_marker_height_;
    }
    marker.pose.orientation.w = 1.0;

    nav_status_marker_pub_.publish(marker);
  }

  void renderTrackingDebugView(const ros::TimerEvent &)
  {
    try {
      renderTrackingDebugViewImpl();
    } catch (const std::exception & ex) {
      ROS_WARN_THROTTLE(2.0, "OpenCV tracking debug view exception: %s", ex.what());
    }
  }

  void renderTrackingDebugViewImpl()
  {
    if (!enable_tracking_debug_view_ || debug_view_disabled_) {
      return;
    }
    if (global_plan_.empty()) {
      return;
    }

    RobotPose2D robot_pose;
    if (!lookupRobotPose2D(robot_pose)) {
      return;
    }

    const int image_size = std::max(240, tracking_debug_view_size_px_);
    const double pixels_per_meter = std::max(10.0, tracking_debug_view_pixels_per_meter_);
    const cv::Point center(image_size / 2, image_size / 2);
    cv::Mat image(image_size, image_size, CV_8UC3, cv::Scalar(18, 24, 28));

    cv::line(image, cv::Point(center.x, 0), cv::Point(center.x, image_size),
      cv::Scalar(48, 64, 70), 1);
    cv::line(image, cv::Point(0, center.y), cv::Point(image_size, center.y),
      cv::Scalar(48, 64, 70), 1);
    cv::arrowedLine(image, center, cv::Point(center.x, center.y - 58),
      cv::Scalar(230, 230, 230), 2, cv::LINE_AA, 0, 0.25);
    cv::circle(image, center, 8, cv::Scalar(230, 230, 230), -1, cv::LINE_AA);
    cv::putText(image, "robot +X", cv::Point(center.x + 10, center.y - 62),
      cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(230, 230, 230), 1, cv::LINE_AA);

    std::vector<cv::Point> projected_points;
    projected_points.reserve(global_plan_.size());
    for (const auto & pose : global_plan_) {
      projected_points.push_back(
        projectPlanPoint(robot_pose, pose, center, pixels_per_meter));
    }

    for (std::size_t i = 1; i < projected_points.size(); ++i) {
      cv::line(image, projected_points[i - 1], projected_points[i],
        cv::Scalar(120, 120, 120), 1, cv::LINE_AA);
    }
    for (const auto & point : projected_points) {
      cv::circle(image, point, 3, cv::Scalar(90, 210, 90), -1, cv::LINE_AA);
    }

    if (target_index_ >= 0 && target_index_ < static_cast<int>(projected_points.size())) {
      const auto target_point = projected_points[static_cast<std::size_t>(target_index_)];
      cv::circle(image, target_point, 12, cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
      cv::circle(image, target_point, 4, cv::Scalar(0, 0, 255), -1, cv::LINE_AA);
    }

    double final_yaw_error = 0.0;
    if (drawFinalGoalYaw(image, robot_pose, center, pixels_per_meter, final_yaw_error)) {
      char goal_yaw_text[160];
      std::snprintf(goal_yaw_text, sizeof(goal_yaw_text), "goal yaw err: %.1f deg",
        final_yaw_error * 180.0 / M_PI);
      cv::putText(image, goal_yaw_text,
        cv::Point(16, 108), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(0, 230, 255), 1,
        cv::LINE_AA);
    }

    cv::putText(image, "tracking index: " + std::to_string(target_index_),
      cv::Point(16, 28), cv::FONT_HERSHEY_SIMPLEX, 0.65, cv::Scalar(80, 190, 255), 2,
      cv::LINE_AA);
    char pose_text[160];
    std::snprintf(pose_text, sizeof(pose_text), "robot map: x=%.2f y=%.2f yaw=%.1f deg",
      robot_pose.x, robot_pose.y, robot_pose.yaw * 180.0 / M_PI);
    cv::putText(image, pose_text,
      cv::Point(16, 56), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(220, 220, 220), 1,
      cv::LINE_AA);
    char cmd_text[160];
    std::snprintf(cmd_text, sizeof(cmd_text), "cmd vel: x=%.3f y=%.3f wz=%.3f",
      last_cmd_vel_.linear.x, last_cmd_vel_.linear.y, last_cmd_vel_.angular.z);
    cv::putText(image, cmd_text,
      cv::Point(16, 82), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(120, 230, 255), 1,
      cv::LINE_AA);
    cv::putText(image, "top = robot forward, red = current target",
      cv::Point(16, image_size - 18), cv::FONT_HERSHEY_SIMPLEX, 0.5,
      cv::Scalar(180, 200, 210), 1, cv::LINE_AA);

    try {
      cv::imshow("geonav3d_controller_xy_tracking", image);
      cv::waitKey(1);
    } catch (const cv::Exception & ex) {
      debug_view_disabled_ = true;
      ROS_WARN("Disable OpenCV tracking debug view: %s", ex.what());
    }
  }

  cv::Point projectPlanPoint(
    const RobotPose2D & robot_pose,
    const geometry_msgs::PoseStamped & pose,
    const cv::Point & center,
    double pixels_per_meter) const
  {
    const double dx_map = pose.pose.position.x - robot_pose.x;
    const double dy_map = pose.pose.position.y - robot_pose.y;
    const double cos_yaw = std::cos(robot_pose.yaw);
    const double sin_yaw = std::sin(robot_pose.yaw);
    const double base_x = cos_yaw * dx_map + sin_yaw * dy_map;
    const double base_y = -sin_yaw * dx_map + cos_yaw * dy_map;

    return cv::Point(
      static_cast<int>(std::round(center.x - base_y * pixels_per_meter)),
      static_cast<int>(std::round(center.y - base_x * pixels_per_meter)));
  }

  bool drawFinalGoalYaw(
    cv::Mat & image,
    const RobotPose2D & robot_pose,
    const cv::Point & center,
    double pixels_per_meter,
    double & yaw_error) const
  {
    if (global_plan_.empty()) {
      return false;
    }

    const auto & final_pose = global_plan_.back();
    const cv::Point final_point =
      projectPlanPoint(robot_pose, final_pose, center, pixels_per_meter);
    const double goal_yaw = tf2::getYaw(final_pose.pose.orientation);
    yaw_error = normalizeAngle(goal_yaw - robot_pose.yaw);
    const double goal_yaw_in_robot_frame = yaw_error;
    const double arrow_length_px = std::max(26.0, pixels_per_meter * 0.35);
    const cv::Point arrow_end(
      static_cast<int>(std::round(
        final_point.x - std::sin(goal_yaw_in_robot_frame) * arrow_length_px)),
      static_cast<int>(std::round(
        final_point.y - std::cos(goal_yaw_in_robot_frame) * arrow_length_px)));

    cv::circle(image, final_point, 10, cv::Scalar(0, 230, 255), 2, cv::LINE_AA);
    cv::arrowedLine(image, final_point, arrow_end, cv::Scalar(0, 230, 255), 2,
      cv::LINE_AA, 0, 0.30);
    return true;
  }

  void trackFinalPose(
    const geometry_msgs::PoseStamped & final_pose_base,
    const geometry_msgs::PoseStamped & final_pose_map)
  {
    geometry_msgs::Twist cmd_vel;
    const double final_xy_dist = std::hypot(
      final_pose_base.pose.position.x, final_pose_base.pose.position.y);
    const bool final_position_reached = final_xy_dist < goal_position_tolerance_;
    double final_yaw_error = 0.0;
    if (align_final_yaw_) {
      if (!computeFinalYawErrorXY(final_pose_map, final_yaw_error)) {
        return;
      }
    }

    const bool final_yaw_reached =
      !align_final_yaw_ || std::abs(final_yaw_error) < goal_yaw_tolerance_;
    if (final_position_reached && final_yaw_reached) {
      finishNavigationAtGoal();
      return;
    }

    if(!final_position_reached) {
      if(enable_lateral_motion_) {
        cmd_vel.linear.x=clamp(final_pose_base.pose.position.x*linear_gain_,-max_reverse_speed_,max_linear_speed_);
        cmd_vel.linear.y=clamp(final_pose_base.pose.position.y*lateral_gain_,-max_lateral_speed_,max_lateral_speed_);
      } else {
        // A Go2 configured without lateral motion must first face the remaining
        // position error; aligning goal yaw early can strand it beside the goal.
        const double heading=std::atan2(final_pose_base.pose.position.y,final_pose_base.pose.position.x);
        cmd_vel.linear.x=clamp(final_xy_dist*linear_gain_*std::max(0.0,std::cos(heading)),0.0,max_linear_speed_);
        cmd_vel.angular.z=clamp(heading*heading_gain_,-max_angular_speed_,max_angular_speed_);
      }
    } else if(!final_yaw_reached) {
      // The proportional yaw command can fall below the deadband before the
      // tolerance is reached. Keep a bounded minimum turn until it is reached.
      cmd_vel.angular.z=std::copysign(std::min(max_angular_speed_,
        std::max(angular_deadband_,std::abs(final_yaw_error*final_yaw_gain_))),final_yaw_error);
    }

    // Intermediate event: XY is at the goal but yaw hasn't snapped yet. This
    // is the situation a hand-carried test almost always sits in (no precise
    // yaw control), so we surface it explicitly instead of staying silent
    // and letting the user wonder whether the controller is broken.
    if (final_position_reached && !final_yaw_reached &&
        last_nav_status_code_ != "goal_xy_reached" &&
        last_nav_status_code_ != "goal_reached") {
      char buf[160];
      std::snprintf(buf, sizeof(buf),
        "Reached XY (%.2f m). Aligning yaw (err=%.2f rad, tol=%.2f).",
        final_xy_dist, final_yaw_error, goal_yaw_tolerance_);
      publishNavStatus("goal_xy_reached", buf);
    }

    publishCmd(cmd_vel);
  }

  void finishNavigationAtGoal()
  {
    // 记录刚完成的目标，用于抑制局部规划器到达后重发的同目标路径
    //（避免 goal_reached / navigating 高频抖动，见 onPath 注释）。
    if (!global_plan_.empty()) {
      completed_goal_ = global_plan_.back();
      goal_hold_reason_ = GoalHoldReason::kGoalReached;
    }
    pending_plan_.clear();
    clearActivePlan();
    publishZeroBurst();
    publishNavStatus("goal_reached",
      "Goal reached within position and yaw tolerances. Controller is idle.");
    ROS_INFO(
      "Goal reached within position and yaw tolerances. Navigation finished and controller is idle.");
  }

  // 判断新收到的路径是否指向「刚完成的目标」且机器人仍停在目标附近。
  // 是 → 抑制（不重新激活跟踪）；否 → 解除抑制并按正常流程处理。
  bool shouldHoldCompletedGoal(const std::vector<geometry_msgs::PoseStamped> & poses)
  {
    if (goal_hold_reason_ != GoalHoldReason::kGoalReached || poses.empty()) {
      return false;
    }
    const auto & p_new = poses.back().pose;
    const auto & p_done = completed_goal_.pose;

    // 终点是否一致（XY + 期望航向）。阈值取比到达容差略宽，
    // 覆盖局部规划器贴地/采样造成的毫厘差异。
    const double d_end = std::hypot(
      p_new.position.x - p_done.position.x, p_new.position.y - p_done.position.y);
    const double yaw_diff = std::abs(normalizeAngle(
      tf2::getYaw(p_new.orientation) - tf2::getYaw(p_done.orientation)));
    const double same_goal_xy = std::max(0.20, goal_position_tolerance_ * 2.0);
    const double same_goal_yaw = std::max(0.20, goal_yaw_tolerance_ * 2.0);
    if (d_end > same_goal_xy || yaw_diff > same_goal_yaw) {
      goal_hold_reason_ = GoalHoldReason::kNone;   // 新目标 → 解除抑制
      return false;
    }

    // 机器人被挪走（遥控/搬动）超出保持半径 → 解除抑制，允许重新回到该目标。
    RobotPose2D robot_pose;
    if (lookupRobotPose2D(robot_pose)) {
      const double d_robot = std::hypot(
        p_done.position.x - robot_pose.x, p_done.position.y - robot_pose.y);
      if (d_robot > std::max(0.5, goal_position_tolerance_ * 4.0)) {
        goal_hold_reason_ = GoalHoldReason::kNone;
        return false;
      }
    }
    return true;
  }

  bool computeFinalYawErrorXY(
    const geometry_msgs::PoseStamped & final_pose_in,
    double & yaw_error)
  {
    RobotPose2D robot_pose;
    if (!lookupRobotPose2D(robot_pose)) {
      return false;
    }

    geometry_msgs::PoseStamped final_pose_map = final_pose_in;
    if (final_pose_map.header.frame_id.empty()) {
      final_pose_map.header.frame_id = map_frame_;
    }
    final_pose_map.header.stamp = ros::Time(0);

    try {
      if (final_pose_map.header.frame_id != map_frame_) {
        final_pose_map = tf_buffer_.transform(final_pose_map, map_frame_, ros::Duration(0.05));
      }
    } catch (const tf2::TransformException & ex) {
      ROS_WARN_THROTTLE(2.0,
        "Transform final pose yaw %s -> %s failed: %s",
        final_pose_map.header.frame_id.c_str(), map_frame_.c_str(), ex.what());
      return false;
    }

    const double goal_yaw = tf2::getYaw(final_pose_map.pose.orientation);
    yaw_error = normalizeAngle(goal_yaw - robot_pose.yaw);
    return true;
  }

  void publishCmd(const geometry_msgs::Twist & cmd_vel)
  {
    geometry_msgs::Twist out = cmd_vel;
    if(!std::isfinite(out.linear.x)||!std::isfinite(out.linear.y)||!std::isfinite(out.angular.z)) {
      publishZeroBurst();return;
    }
    out.linear.x=clamp(out.linear.x,-max_reverse_speed_,max_linear_speed_);
    out.linear.y=enable_lateral_motion_?clamp(out.linear.y,-max_lateral_speed_,max_lateral_speed_):0;
    out.angular.z=clamp(out.angular.z,-max_angular_speed_,max_angular_speed_);
    if (enable_local_obstacle_check_) {
      applySafetyFilter(out);
    }
    if (enable_velocity_smoother_) {
      // 不直接下发：交给平滑器定时器以固定频率做 EMA + 加速度限制后再发布。
      smoother_target_ = out;
      smoother_target_stamp_ = ros::Time::now();
      smoother_active_ = true;
      return;
    }
    rawPublish(out);
  }

  // 真正把 Twist 发布到底盘话题（主 cmd_vel + 镜像 extra_cmd_vel），并缓存供调试视图使用。
  void rawPublish(const geometry_msgs::Twist & twist)
  {
    geometry_msgs::Twist safe=twist;
    if(!std::isfinite(safe.linear.x)||!std::isfinite(safe.linear.y)||!std::isfinite(safe.angular.z))safe=geometry_msgs::Twist();
    safe.linear.x=clamp(safe.linear.x,-max_reverse_speed_,max_linear_speed_);
    safe.linear.y=enable_lateral_motion_?clamp(safe.linear.y,-max_lateral_speed_,max_lateral_speed_):0;
    safe.angular.z=clamp(safe.angular.z,-max_angular_speed_,max_angular_speed_);
    safe.linear.z=0;safe.angular.x=0;safe.angular.y=0;
    if(autonomy_command_ && (!plannerFresh()||local_planner_paused_||!alignmentFresh()))safe=geometry_msgs::Twist();
    applySafetyFilter(safe);
    if(isApproxZeroTwist(safe) && isNonZeroTwist(twist)) {
      smoother_smoothed_=geometry_msgs::Twist();smoother_target_=geometry_msgs::Twist();
    }
    last_cmd_vel_ = safe;
    cmd_pub_.publish(safe);
    for (auto & pub : cmd_extra_pubs_) {
      pub.publish(safe);
    }
  }

  // 单个速度分量的平滑：先 EMA 逼近目标，再用单步加速度上限裁切变化量。
  static double smoothComponent(double current, double target, double alpha, double max_step)
  {
    const double ema = alpha * target + (1.0 - alpha) * current;
    double delta = ema - current;
    if (delta > max_step) delta = max_step;
    else if (delta < -max_step) delta = -max_step;
    return current + delta;
  }

  static bool isApproxZeroTwist(const geometry_msgs::Twist & t)
  {
    constexpr double eps = 1.0e-3;
    return std::abs(t.linear.x) < eps && std::abs(t.linear.y) < eps &&
           std::abs(t.angular.z) < eps;
  }

  void onSmootherTimer(const ros::TimerEvent &)
  {
    if (!enable_velocity_smoother_ || !smoother_active_) {
      return;
    }
    const double dt = 1.0 / std::max(1.0, smoother_rate_);

    // 看门狗：长时间没有新指令 → 立即归零，避免失联后维持旧速度。
    geometry_msgs::Twist target = smoother_target_;
    if ((ros::Time::now() - smoother_target_stamp_).toSec() > smoother_cmd_timeout_) {
      publishZeroBurst();return;
    }

    smoother_smoothed_.linear.x = smoothComponent(
      smoother_smoothed_.linear.x, target.linear.x,
      smoother_alpha_linear_, smoother_max_accel_linear_ * dt);
    smoother_smoothed_.linear.y = smoothComponent(
      smoother_smoothed_.linear.y, target.linear.y,
      smoother_alpha_linear_, smoother_max_accel_linear_ * dt);
    smoother_smoothed_.angular.z = smoothComponent(
      smoother_smoothed_.angular.z, target.angular.z,
      smoother_alpha_angular_, smoother_max_accel_angular_ * dt);

    rawPublish(smoother_smoothed_);

    // 目标与输出都已基本归零：维持若干帧 0 后转入休眠，避免空闲时持续刷 0。
    if (isApproxZeroTwist(target) && isApproxZeroTwist(smoother_smoothed_)) {
      if (++smoother_zero_ticks_ > 3) {
        smoother_smoothed_ = geometry_msgs::Twist();
        smoother_active_ = false;
        smoother_zero_ticks_ = 0;
      }
    } else {
      smoother_zero_ticks_ = 0;
    }
  }

  // ---- 局部安全速度过滤器 ----
  // 按点云采集时间变换到机身坐标，限制采样点数；覆盖前进、后退和旋转。
  // 平滑前后均检查制动过程的机身扫掠体，数据失效或预测碰撞立即输出零速度。
  void onObstacleCloud(const sensor_msgs::PointCloud2::ConstPtr & msg)
  {
    safety_cloud_valid_=false;
    if(!enable_local_obstacle_check_ || !msg || !geonav3d::validXYZ(*msg) ||
       !geonav3d::fresh(ros::Time::now().toSec(),msg->header.stamp.toSec(),local_max_cloud_age_sec_))return;
    const std::string base=active_base_frame_.empty()?base_frame_:active_base_frame_;
    geometry_msgs::TransformStamped transform;
    try {transform=tf_buffer_.lookupTransform(base,msg->header.frame_id,msg->header.stamp,ros::Duration(0.01));}
    catch(const tf2::TransformException& ex) {ROS_WARN_THROTTLE(2,"[safety] %s",ex.what());return;}
    tf2::Quaternion q;tf2::fromMsg(transform.transform.rotation,q);tf2::Matrix3x3 rotation(q);
    const auto& tr=transform.transform.translation;
    std::vector<geonav3d::Point2> points;points.reserve(safety_max_points_);
    sensor_msgs::PointCloud2ConstIterator<float> x(*msg,"x"),y(*msg,"y"),z(*msg,"z");
    const std::size_t total=std::size_t(msg->width)*msg->height;
    const std::size_t stride=geonav3d::sampleStride(total,safety_max_points_);
    std::size_t finite=0;
    for(std::size_t i=0;i<total;x+=std::min(stride,total-i),y+=std::min(stride,total-i),z+=std::min(stride,total-i),i+=stride) {
      if(!std::isfinite(*x)||!std::isfinite(*y)||!std::isfinite(*z))continue;
      ++finite;auto p=rotation*tf2::Vector3(*x,*y,*z)+tf2::Vector3(tr.x,tr.y,tr.z);
      if(p.z()<local_check_z_min_||p.z()>local_check_z_max_||std::hypot(p.x(),p.y())>local_check_x_max_)continue;
      if(std::abs(p.x())<safety_half_length_ && std::abs(p.y())<safety_half_width_)continue;
      points.push_back({p.x(),p.y()});
    }
    safety_points_.swap(points);safety_cloud_valid_=finite>0;
    safety_stamp_=msg->header.stamp;safety_wall_=ros::WallTime::now();
  }

  bool plannerFresh() const {
    if(!require_local_planner_)return true;
    return !last_planner_wall_.isZero() && !last_path_wall_.isZero() &&
      (ros::WallTime::now()-last_planner_wall_).toSec()<=local_path_timeout_ &&
      (ros::WallTime::now()-last_path_wall_).toSec()<=local_path_timeout_ &&
      geonav3d::fresh(ros::Time::now().toSec(),last_path_stamp_.toSec(),local_path_timeout_);
  }

  bool alignmentFresh() const {
    return !require_map_alignment_ || (!alignment_wall_.isZero() &&
      (ros::WallTime::now()-alignment_wall_).toSec()<=map_alignment_timeout_ &&
      geonav3d::fresh(ros::Time::now().toSec(),alignment_stamp_.toSec(),map_alignment_timeout_));
  }

  void applySafetyFilter(geometry_msgs::Twist& twist) const {
    if(!enable_local_obstacle_check_ || !isNonZeroTwist(twist))return;
    if(!safety_cloud_valid_ || !geonav3d::fresh(ros::Time::now().toSec(),safety_stamp_.toSec(),local_max_cloud_age_sec_) ||
       (ros::WallTime::now()-safety_wall_).toSec()>local_max_cloud_age_sec_) {
      twist=geometry_msgs::Twist();return;
    }
    const geonav3d::Velocity velocity{twist.linear.x,twist.linear.y,twist.angular.z};
    if(geonav3d::brakingCollision(safety_points_,velocity,safety_half_length_,safety_half_width_,safety_margin_,
         safety_latency_,safety_brake_,safety_yaw_brake_))twist=geometry_msgs::Twist();
  }

  bool transformToBase(
    const geometry_msgs::PoseStamped & pose_in,
    geometry_msgs::PoseStamped & pose_out)
  {
    RobotPose2D unused_pose;
    if (active_base_frame_.empty() && !lookupRobotPose2D(unused_pose)) {
      return false;
    }
    const std::string base_frame =
      active_base_frame_.empty() ? base_frame_ : active_base_frame_;

    geometry_msgs::PoseStamped stamped = pose_in;
    if (stamped.header.frame_id.empty()) {
      stamped.header.frame_id = map_frame_;
    }
    stamped.header.stamp = ros::Time(0);

    try {
      tf_buffer_.transform(stamped, pose_out, base_frame, ros::Duration(0.05));
      applyRobotCenterOffsetToRelativePose(base_frame, pose_out);
      return true;
    } catch (const tf2::TransformException & ex) {
      ROS_WARN_THROTTLE(2.0,
        "Transform %s -> %s failed: %s",
        stamped.header.frame_id.c_str(), base_frame.c_str(), ex.what());
      return false;
    }
  }

  std::vector<std::string> getBaseFrameCandidates() const
  {
    std::vector<std::string> candidates;
    const auto add_candidate = [&candidates](const std::string & frame) {
      if (!frame.empty() &&
          std::find(candidates.begin(), candidates.end(), frame) == candidates.end())
      {
        candidates.push_back(frame);
      }
    };

    add_candidate(base_frame_);
    for (const auto & frame : splitCsv(base_frame_candidates_csv_)) {
      add_candidate(frame);
    }
    return candidates;
  }

  bool shouldApplyRobotCenterOffset(const std::string & frame) const
  {
    return frame == robot_center_offset_frame_;
  }

  void applyRobotCenterOffset(const std::string & frame, RobotPose2D & robot_pose) const
  {
    if (!shouldApplyRobotCenterOffset(frame)) {
      return;
    }
    const double cos_yaw = std::cos(robot_pose.yaw);
    const double sin_yaw = std::sin(robot_pose.yaw);
    robot_pose.x += cos_yaw * robot_center_offset_x_ - sin_yaw * robot_center_offset_y_;
    robot_pose.y += sin_yaw * robot_center_offset_x_ + cos_yaw * robot_center_offset_y_;
    robot_pose.z += robot_center_offset_z_;
  }

  void applyRobotCenterOffsetToRelativePose(
    const std::string & frame,
    geometry_msgs::PoseStamped & pose) const
  {
    if (!shouldApplyRobotCenterOffset(frame)) {
      return;
    }
    pose.pose.position.x -= robot_center_offset_x_;
    pose.pose.position.y -= robot_center_offset_y_;
    pose.pose.position.z -= robot_center_offset_z_;
  }

  static std::vector<std::string> splitCsv(const std::string & text)
  {
    std::vector<std::string> parts;
    std::string current;
    for (const char ch : text) {
      if (ch == ',') {
        const auto trimmed = trim(current);
        if (!trimmed.empty()) {
          parts.push_back(trimmed);
        }
        current.clear();
      } else {
        current.push_back(ch);
      }
    }
    const auto trimmed = trim(current);
    if (!trimmed.empty()) {
      parts.push_back(trimmed);
    }
    return parts;
  }

  static std::string trim(const std::string & text)
  {
    std::size_t first = 0;
    while (first < text.size() && std::isspace(static_cast<unsigned char>(text[first]))) {
      ++first;
    }
    std::size_t last = text.size();
    while (last > first && std::isspace(static_cast<unsigned char>(text[last - 1]))) {
      --last;
    }
    return text.substr(first, last - first);
  }

  static double clamp(double value, double min_value, double max_value)
  {
    return std::max(min_value, std::min(max_value, value));
  }

  static double applyDeadband(double value, double deadband)
  {
    return std::abs(value) < deadband ? 0.0 : value;
  }

  static double normalizeAngle(double angle)
  {
    return std::atan2(std::sin(angle), std::cos(angle));
  }

  ros::NodeHandle pnh_;
  std::string path_topic_, start_navigation_topic_, stop_navigation_topic_;
  std::string cmd_vel_topic_, manual_cmd_vel_topic_, tracking_point_marker_topic_;
  std::string map_frame_, base_frame_, base_frame_candidates_csv_;
  std::string robot_center_offset_frame_;
  double robot_center_offset_x_, robot_center_offset_y_, robot_center_offset_z_;
  bool require_start_command_;
  double control_frequency_;
  double lookahead_distance_;
  double tracking_point_reached_xy_tolerance_;
  double tracking_point_marker_scale_;
  bool enable_tracking_debug_view_;
  int tracking_debug_view_size_px_;
  double tracking_debug_view_pixels_per_meter_;
  double tracking_debug_view_frequency_;
  double goal_position_tolerance_, goal_yaw_tolerance_;
  double linear_gain_, lateral_gain_, heading_gain_;
  double cross_track_angular_gain_, final_yaw_gain_;
  bool enable_lateral_motion_;
  double max_linear_speed_, max_lateral_speed_, max_angular_speed_;
  double max_reverse_speed_{0.12};
  bool align_final_yaw_;
  double linear_deadband_, lateral_deadband_, angular_deadband_;

  // Local safety velocity filter
  bool enable_local_obstacle_check_;
  std::string local_obstacle_cloud_topic_;
  double local_check_x_max_;
  double local_check_z_min_, local_check_z_max_;
  double local_max_cloud_age_sec_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  ros::Subscriber path_sub_, start_navigation_sub_, stop_navigation_sub_, manual_cmd_sub_;
  ros::Subscriber local_planner_status_sub_;
  ros::Subscriber obstacle_cloud_sub_;
  ros::Publisher cmd_pub_, tracking_marker_pub_;
  std::vector<ros::Publisher> cmd_extra_pubs_;
  std::vector<std::string> cmd_extra_topic_names_;
  ros::Publisher nav_status_pub_, nav_status_marker_pub_;
  ros::ServiceServer reload_params_srv_;
  ros::Timer control_timer_, debug_view_timer_;

  std::string nav_status_topic_, nav_status_marker_topic_;
  std::string local_planner_status_topic_;
  bool local_planner_paused_{false};
  bool autonomy_hold_{false};ros::Time hold_stamp_;ros::Subscriber global_epoch_sub_;ros::Publisher cancel_global_pub_;
  bool require_map_alignment_{false};double map_alignment_timeout_{8};ros::Time alignment_stamp_;
  ros::WallTime alignment_wall_;ros::Subscriber alignment_sub_;
  bool require_local_planner_{false},autonomy_command_{false},safety_cloud_valid_{false};
  double local_path_timeout_{0.4},pose_timeout_{0.3};
  double safety_half_length_{0.4},safety_half_width_{0.17},safety_margin_{0.035};
  double safety_brake_{0.45},safety_yaw_brake_{1},safety_latency_{0.2};int safety_max_points_{6000};
  ros::Time last_path_stamp_,safety_stamp_;
  ros::WallTime last_path_wall_,last_planner_wall_,safety_wall_;
  std::vector<geonav3d::Point2> safety_points_;
  double nav_status_marker_height_, nav_status_marker_scale_, nav_status_marker_hold_sec_;
  std::string last_nav_status_code_, last_nav_status_message_;
  ros::Time last_nav_status_stamp_;

  std::vector<geometry_msgs::PoseStamped> global_plan_;
  std::vector<geometry_msgs::PoseStamped> pending_plan_;
  // 同目标路径抑制（见 onPath / finishNavigationAtGoal / shouldHoldCompletedGoal）
  enum class GoalHoldReason { kNone, kGoalReached };
  GoalHoldReason goal_hold_reason_{GoalHoldReason::kNone};
  geometry_msgs::PoseStamped completed_goal_;
  int target_index_;
  bool pose_adjusting_;
  bool goal_reached_;
  bool debug_view_disabled_;
  std::string active_base_frame_;
  geometry_msgs::Twist last_cmd_vel_;

  // ---- 速度平滑器状态 ----
  bool enable_velocity_smoother_{true};
  double smoother_rate_{50.0};
  double smoother_alpha_linear_{0.5};
  double smoother_alpha_angular_{0.5};
  double smoother_max_accel_linear_{1.5};
  double smoother_max_accel_angular_{3.0};
  double smoother_cmd_timeout_{0.3};
  ros::Timer smoother_timer_;
  geometry_msgs::Twist smoother_target_;
  geometry_msgs::Twist smoother_smoothed_;
  ros::Time smoother_target_stamp_;
  bool smoother_active_{false};
  int smoother_zero_ticks_{0};
};

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "geonav3d_controller");
  GeoNav3DController controller;
  ros::spin();
  return 0;
}
