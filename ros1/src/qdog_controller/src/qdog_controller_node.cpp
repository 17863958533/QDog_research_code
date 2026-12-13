#include <algorithm>
#include <string>
#include <vector>

#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <std_msgs/Empty.h>
#include <quadrotor_msgs/PositionCommand.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Float64MultiArray.h>
#include <std_msgs/String.h>
#include <traj_utils/TrackingLimit.h>
#include <traj_utils/TrajectoryProgress.h>
#include <XmlRpcValue.h>

#include "qdog_controller_core.hpp"

namespace
{
qdog::Quat quatFrom(const geometry_msgs::Quaternion & q)
{
  return qdog::Quat{q.w, q.x, q.y, q.z};
}

}  // namespace

class QdogControllerNode
{
public:
  QdogControllerNode()
  : pnh_("~")
  {
    qdog::ControllerParams params;
    pnh_.param("pos_gain", params.pos_gain, params.pos_gain);
    pnh_.param("vel_gain", params.vel_gain, params.vel_gain);
    pnh_.param("yaw_gain", params.yaw_gain, params.yaw_gain);
    pnh_.param("max_vx", params.max_vx, params.max_vx);
    pnh_.param("max_wz", params.max_wz, params.max_wz);
    pnh_.param("linear_accel", params.linear_accel, params.linear_accel);
    pnh_.param("linear_decel", params.linear_decel, params.linear_decel);
    pnh_.param("angular_accel", params.angular_accel, params.angular_accel);
    pnh_.param("linear_jerk", params.linear_jerk, params.linear_jerk);
    pnh_.param("angular_jerk", params.angular_jerk, params.angular_jerk);
    pnh_.param("command_timeout", params.command_timeout, params.command_timeout);
    pnh_.param("odom_timeout", params.odom_timeout, params.odom_timeout);
    pnh_.param("cloud_timeout", params.cloud_timeout, params.cloud_timeout);
    pnh_.param("future_stamp_tolerance", params.future_stamp_tolerance, params.future_stamp_tolerance);
    pnh_.param("turn_in_place_angle", params.turn_in_place_angle, params.turn_in_place_angle);
    pnh_.param("goal_xy", params.goal_xy, params.goal_xy);
    pnh_.param("heading_speed", params.heading_speed, params.heading_speed);
    pnh_.param("catch_up_speed", params.catch_up_speed, params.catch_up_speed);
    pnh_.param("heading_lookahead", params.heading_lookahead, params.heading_lookahead);
    pnh_.param("geometry_speed_low", params.geometry_speed_low, params.geometry_speed_low);
    pnh_.param("geometry_speed_high", params.geometry_speed_high, params.geometry_speed_high);
    double rate = 50.0;
    pnh_.param("rate", rate, rate);
    params.nominal_period = 1.0 / std::max(1.0, rate);
    core_ = qdog::QdogControllerCore(params);
    motion_params_ = params;
    refreshMotionParams();

    std::string odom_topic;
    std::string cmd_topic;
    std::string status_topic;
    std::string cloud_topic;
    std::string progress_topic;
    pnh_.param("odom_topic", odom_topic, std::string("/qdog/odom"));
    pnh_.param("cmd_vel_topic", cmd_topic, std::string("/qdog/nav/cmd_vel"));
    pnh_.param("status_topic", status_topic, std::string("/qdog_controller/status"));
    pnh_.param("cloud_topic", cloud_topic, std::string("/qdog/cloud"));
    pnh_.param("progress_topic", progress_topic, std::string("/drone_0_traj_server/progress"));
    std::vector<std::string> command_topics;
    pnh_.getParam("command_topics", command_topics);
    if (command_topics.empty())
      command_topics = {"/position_cmd", "/planning/pos_cmd"};

    cmd_pub_ = nh_.advertise<geometry_msgs::Twist>(cmd_topic, 1);
    status_pub_ = nh_.advertise<std_msgs::String>(status_topic, 1, true);
    tracking_limit_pub_ = nh_.advertise<traj_utils::TrackingLimit>("/qdog/tracking/speed_limit", 1);
    motion_diagnostics_pub_ = nh_.advertise<std_msgs::Float64MultiArray>(
      "/qdog_controller/motion_diagnostics", 1);
    pnh_.param("require_global_path", require_global_path_, false);
    global_path_sub_ = nh_.subscribe("/planned_path", 1, &QdogControllerNode::onGlobalPath, this);
    cancel_sub_ = nh_.subscribe("/planning/cancel", 1, &QdogControllerNode::onCancel, this);
    odom_sub_ = nh_.subscribe(odom_topic, 1, &QdogControllerNode::onOdom, this);
    cloud_sub_ = nh_.subscribe(cloud_topic, 1, &QdogControllerNode::onCloud, this);
    speed_limit_sub_ = nh_.subscribe("/qdog/planning/speed_limit", 1,
                                    &QdogControllerNode::onSpeedLimit, this);
    progress_sub_ = nh_.subscribe(progress_topic, 1, &QdogControllerNode::onProgress,
                                  this, ros::TransportHints().tcpNoDelay());
    for (const std::string & topic : command_topics)
      command_subs_.push_back(nh_.subscribe<quadrotor_msgs::PositionCommand>(
        topic, 1, [this, topic](const quadrotor_msgs::PositionCommand::ConstPtr & msg) {
          onCommand(msg, topic);
        }));
    timer_ = nh_.createTimer(ros::Duration(params.nominal_period), &QdogControllerNode::onTick, this);
    say("waiting for " + odom_topic + " and a planner command");
  }

private:
  void refreshMotionParams()
  {
    XmlRpc::XmlRpcValue motion;
    if (!pnh_.getParamCached("/qdog/motion", motion) ||
        motion.getType() != XmlRpc::XmlRpcValue::TypeStruct)
      return;
    bool changed = false;
    const auto read = [&](const char *name, double &target) {
      if (!motion.hasMember(name)) return;
      const auto &value = motion[name];
      double number;
      if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble)
        number = static_cast<double>(value);
      else if (value.getType() == XmlRpc::XmlRpcValue::TypeInt)
        number = static_cast<int>(value);
      else
        return;
      if (number != target) {
        target = number;
        changed = true;
      }
    };
    read("max_vx", motion_params_.max_vx);
    read("max_wz", motion_params_.max_wz);
    read("pos_gain", motion_params_.pos_gain);
    read("vel_gain", motion_params_.vel_gain);
    read("yaw_gain", motion_params_.yaw_gain);
    read("turn_in_place", motion_params_.turn_in_place_angle);
    read("goal_xy", motion_params_.goal_xy);
    if (changed)
      core_.setParams(motion_params_);
  }

  void onGlobalPath(const nav_msgs::Path::ConstPtr &msg)
  {
    global_path_valid_ = msg->poses.size() >= 2;
    if (global_path_valid_) {
      const auto & goal = msg->poses.back().pose.position;
      core_.setGoal({goal.x, goal.y, goal.z});
    } else {
      core_.clearGoal();
      if (require_global_path_) clearCommand();
    }
  }
  void onCancel(const std_msgs::Empty::ConstPtr &)
  {
    global_path_valid_ = false;
    clearCommand();
  }
  void clearCommand()
  {
    core_.cancel();
    cmd_pub_.publish(geometry_msgs::Twist());
    say("cancelled; waiting for a new global path and command");
  }

  void say(const std::string & text)
  {
    const auto now = ros::WallTime::now();
    if (text == last_status_ && (now - last_status_at_).toSec() < 0.1) return;
    last_status_ = text; last_status_at_ = now;
    std_msgs::String msg;
    msg.data = text;
    status_pub_.publish(msg);
    ROS_INFO_THROTTLE(2.0, "qdog_controller: %s", text.c_str());
  }

  void onOdom(const nav_msgs::Odometry::ConstPtr & msg)
  {
    qdog::OdomSample sample;
    sample.position = {msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z};
    sample.orientation = quatFrom(msg->pose.pose.orientation);
    sample.stamp = msg->header.stamp.toSec();
    sample.received = ros::Time::now().toSec();
    sample.valid = true;
    core_.setOdom(sample);
  }

  void onCommand(const quadrotor_msgs::PositionCommand::ConstPtr & msg, const std::string & topic)
  {
    if (require_global_path_ && !global_path_valid_) return;
    qdog::CommandSample sample;
    sample.position = {msg->position.x, msg->position.y, msg->position.z};
    sample.velocity = {msg->velocity.x, msg->velocity.y, msg->velocity.z};
    sample.acceleration = {msg->acceleration.x, msg->acceleration.y, msg->acceleration.z};
    sample.yaw = msg->yaw;
    sample.trajectory_id = msg->trajectory_id;
    sample.trajectory_flag = msg->trajectory_flag;
    sample.stamp = msg->header.stamp.toSec();
    sample.received = ros::Time::now().toSec();
    sample.topic = topic;
    sample.valid = true;
    core_.setCommand(sample);
  }

  void onCloud(const sensor_msgs::PointCloud2::ConstPtr & msg)
  {
    core_.setCloudStamp(msg->header.stamp.toSec(), ros::Time::now().toSec());
  }

  void onSpeedLimit(const std_msgs::Float64::ConstPtr & msg)
  {
    core_.setSpeedLimit(msg->data);
  }

  void onProgress(const traj_utils::TrajectoryProgress::ConstPtr & msg)
  {
    qdog::TrajectoryGeometrySample sample;
    if (msg->state == msg->TRACKING || msg->state == msg->COMPLETE) {
      sample.trajectory_id = msg->active_id;
      sample.tangent_yaw = msg->tangent_yaw;
      sample.curvature = msg->curvature;
      sample.nominal_speed = msg->nominal_speed;
      sample.stamp = msg->header.stamp.toSec();
      sample.received = ros::Time::now().toSec();
      sample.geometry_valid = msg->geometry_valid;
      sample.complete = msg->state == msg->COMPLETE;
    }
    core_.setTrajectoryGeometry(sample);
  }

  void onTick(const ros::TimerEvent &)
  {
    const auto wall_now = ros::WallTime::now();
    if ((wall_now - last_motion_check_).toSec() >= 0.1) {
      refreshMotionParams();
      last_motion_check_ = wall_now;
    }
    const auto now = ros::Time::now();
    const qdog::ControlOutput output = core_.tick(now.toSec());
    geometry_msgs::Twist twist;
    twist.linear.x = output.twist.vx;
    twist.angular.z = output.twist.wz;
    cmd_pub_.publish(twist);
    if (output.tracking_trajectory_id > 0) {
      traj_utils::TrackingLimit limit;
      limit.header.stamp = now;
      limit.trajectory_id = output.tracking_trajectory_id;
      limit.max_speed = output.tracking_speed_limit;
      tracking_limit_pub_.publish(limit);
    }
    if (motion_diagnostics_pub_.getNumSubscribers() > 0) {
      const auto &d = output.diagnostics;
      std_msgs::Float64MultiArray message;
      // qdog_motion_v1 columns: time, trajectory_id, reference_speed,
      // nominal_speed, geometry_weight, curvature, heading_error, along_error,
      // cross_error, tracking_cap, target_vx, target_wz, output_vx, output_wz,
      // linear_accel, angular_accel, endpoint. SI units; time is ROS seconds.
      message.data = {now.toSec(), d.trajectory_id, d.reference_speed,
        d.nominal_speed, d.geometry_weight, d.curvature, d.heading_error,
        d.along_error, d.cross_error, d.tracking_cap, d.target_vx, d.target_wz,
        d.output_vx, d.output_wz, d.linear_accel, d.angular_accel, d.endpoint};
      message.layout.dim.resize(1);
      message.layout.dim[0].label = "qdog_motion_v1";
      message.layout.dim[0].size = message.data.size();
      message.layout.dim[0].stride = message.data.size();
      motion_diagnostics_pub_.publish(message);
    }
    if (!output.status.empty()) say(output.status);
    else say("waiting for a new global path and planner command");
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  qdog::QdogControllerCore core_;
  qdog::ControllerParams motion_params_;
  ros::WallTime last_motion_check_;
  ros::Publisher cmd_pub_;
  ros::Publisher status_pub_;
  ros::Publisher tracking_limit_pub_;
  ros::Publisher motion_diagnostics_pub_;
  ros::Subscriber odom_sub_;
  ros::Subscriber cloud_sub_;
  ros::Subscriber speed_limit_sub_;
  ros::Subscriber progress_sub_;
  ros::Subscriber global_path_sub_, cancel_sub_;
  bool require_global_path_{false}, global_path_valid_{false};
  std::vector<ros::Subscriber> command_subs_;
  ros::Timer timer_;
  std::string last_status_;
  ros::WallTime last_status_at_;
};

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "qdog_controller");
  QdogControllerNode node;
  ros::spin();
  return 0;
}
