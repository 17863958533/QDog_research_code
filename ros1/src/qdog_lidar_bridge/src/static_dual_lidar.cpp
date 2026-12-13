// Static hardware acquisition only. No navigation or actuation publishers.
#include <ros/ros.h>
#include <livox_ros_driver2/CustomMsg.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/Imu.h>
#include <std_msgs/String.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <Eigen/Geometry>
#include <deque>
#include <algorithm>
#include <array>
#include <sstream>
#include <cstring>
#include <cmath>
#include <vector>
#include "qdog_lidar_bridge/fixed_self_filter.hpp"
#include "qdog_lidar_bridge/dual_lidar_sync.hpp"

class StaticDualLidar {
  using Cloud = livox_ros_driver2::CustomMsg;
  ros::NodeHandle nh_, pnh_{"~"};
  ros::Publisher custom_, pc_, imu_, status_, raw_cloud_[2], raw_imu_[2];
  ros::Subscriber clouds_[2], imus_[2];
  ros::Timer timer_;
  tf2_ros::StaticTransformBroadcaster tf_;
  Eigen::Matrix3d R_[2]; Eigen::Vector3d t_[2], imu_xyz_[2];
  static constexpr size_t kPairQueueSize = 4;
  std::deque<Cloud::ConstPtr> pending_[2];
  ros::WallTime last_cloud_[2], last_imu_[2], start_;
  uint64_t input_[2]{}, imu_count_[2]{}, dropped_[2]{}, fused_{}, unsynced_[2]{};
  uint64_t filter_input_points_[2]{}, filter_output_points_[2]{}, body_filtered_[2]{}, housing_filtered_[2]{};
  uint64_t last_time_[2]{}, last_output_tail_{}, scan_window_ns_{};
  uint64_t time_clipped_[2]{}, empty_pairs_{};
  double skew_{}, pair_window_{}, sync_warmup_{3.0};
  std::string calibration_;
  const std::string names_[2]{"upper", "lower"};
  bool self_filter_enabled_{true};
  std::vector<qdog_lidar_bridge::FixedSelfBox> self_boxes_;

  void addSelfBox(const Eigen::Vector3d& center, const Eigen::Matrix3d& rotation,
                  const std::vector<double>& size) {
    if(size.size()!=3) throw std::runtime_error("self_filter box size must have three dimensions");
    qdog_lidar_bridge::FixedSelfBox box;
    for(int axis=0;axis<3;++axis){
      if(!std::isfinite(size[axis])||size[axis]<=0) throw std::runtime_error("self_filter box dimensions must be positive and finite");
      box.center[axis]=center[axis];box.half_size[axis]=size[axis]*.5;
      for(int col=0;col<3;++col)box.rotation[axis*3+col]=rotation(axis,col);
    }
    self_boxes_.push_back(box);
  }

  int selfPointKind(const Eigen::Vector3d& p) const {
    if(!self_filter_enabled_) return 0;
    for(size_t i=0;i<self_boxes_.size();++i)
      if(self_boxes_[i].contains(p.x(),p.y(),p.z())) return i==0?1:2;
    return 0;
  }

  void addTf(std::vector<geometry_msgs::TransformStamped>& transforms,
             const std::string& parent, const std::string& child,
             const Eigen::Vector3d& t, const Eigen::Matrix3d& r) {
    geometry_msgs::TransformStamped tr;
    tr.header.stamp = ros::Time::now(); tr.header.frame_id = parent; tr.child_frame_id = child;
    tr.transform.translation.x=t.x(); tr.transform.translation.y=t.y(); tr.transform.translation.z=t.z();
    Eigen::Quaterniond q(r);
    tr.transform.rotation.x=q.x();tr.transform.rotation.y=q.y();tr.transform.rotation.z=q.z();tr.transform.rotation.w=q.w();
    transforms.push_back(tr);
  }

 public:
  StaticDualLidar() {
    start_=ros::WallTime::now();
    pnh_.param("pair_window", pair_window_, 0.010);
    double scan_window;
    pnh_.param("scan_window", scan_window, 0.100);
    pnh_.param("sync_warmup",sync_warmup_,3.0);
    if (!(pair_window_ > 0.0 && pair_window_ <= 0.2)) pair_window_ = 0.010;
    if (!(scan_window > 0.0 && scan_window <= 0.2)) scan_window = 0.100;
    scan_window_ns_ = static_cast<uint64_t>(std::llround(scan_window * 1e9));
    if(!(sync_warmup_>=0.0 && sync_warmup_<=15.0)) sync_warmup_=3.0;
    pnh_.param<std::string>("calibration_status",calibration_,"CAD prior; static validation pending");
    std::vector<geometry_msgs::TransformStamped> transforms;
    for(int i=0;i<2;++i) {
      std::vector<double> xyz, rpy, imu_xyz;
      if(!pnh_.getParam(names_[i]+"/xyz",xyz)||xyz.size()!=3 || !pnh_.getParam(names_[i]+"/rpy",rpy)||rpy.size()!=3)
        throw std::runtime_error("Each lidar requires explicit xyz and rpy from validated configuration");
      t_[i]=Eigen::Vector3d(xyz[0],xyz[1],xyz[2]);
      if(!pnh_.getParam(names_[i]+"/imu_xyz",imu_xyz)||imu_xyz.size()!=3)
        throw std::runtime_error("Explicit nominal IMU lever arm required");
      imu_xyz_[i]=Eigen::Vector3d(imu_xyz[0],imu_xyz[1],imu_xyz[2]);
      R_[i]=(Eigen::AngleAxisd(rpy[2],Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(rpy[1],Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(rpy[0],Eigen::Vector3d::UnitX())).toRotationMatrix();
      std::string frame="mid360s_"+names_[i]+"_lidar";
      addTf(transforms,"base_link",frame,t_[i],R_[i]);
      addTf(transforms,frame,"mid360s_"+names_[i]+"_imu",imu_xyz_[i],Eigen::Matrix3d::Identity());
      raw_cloud_[i]=nh_.advertise<Cloud>("/mid360s/"+names_[i]+"/lidar",2);
      raw_imu_[i]=nh_.advertise<sensor_msgs::Imu>("/mid360s/"+names_[i]+"/imu_raw_g",64);
      const std::string &suffix=names_[i];
      clouds_[i]=nh_.subscribe<Cloud>("/livox/lidar_"+suffix,kPairQueueSize,[this,i](const Cloud::ConstPtr& m){cloud(m,i);});
      imus_[i]=nh_.subscribe<sensor_msgs::Imu>("/livox/imu_"+suffix,128,[this,i](const sensor_msgs::Imu::ConstPtr& m){imu(m,i);});
    }
    pnh_.param("self_filter/enabled",self_filter_enabled_,true);
    if(self_filter_enabled_){
      // Only known fixed solids from robot.urdf, with no outward inflation.
      // This preserves the floor and nearby real obstacles even when prone.
      std::vector<double> center{0.0000000149,0.,-0.0000000931};
      std::vector<double> body_size{0.5114000399,0.2623988647,0.1864956204};
      pnh_.getParam("self_filter/body_center",center);
      pnh_.getParam("self_filter/body_size",body_size);
      if(center.size()!=3 || !std::all_of(center.begin(),center.end(),[](double v){return std::isfinite(v);}))
        throw std::runtime_error("self_filter body center must have three finite coordinates");
      addSelfBox(Eigen::Vector3d(center[0],center[1],center[2]),Eigen::Matrix3d::Identity(),body_size);
      bool housings=true;pnh_.param("self_filter/sensor_housings",housings,true);
      if(housings){
        // Optical origin is mount z=.047; the housing center is mount z=.030.
        for(int i=0;i<2;++i)
          addSelfBox(t_[i]+R_[i]*Eigen::Vector3d(0.,0.,-.017),R_[i],{.065,.065,.060});
      }
    }
    // qdog_imu has body-parallel axes at the UPPER IMU origin. This does not
    // pretend that rotating accelerations compensates angular lever-arm terms.
    addTf(transforms,"base_link","qdog_imu",t_[0]+R_[0]*imu_xyz_[0],Eigen::Matrix3d::Identity());
    addTf(transforms,"base_link","dual_lidar_center",0.5*(t_[0]+t_[1]),Eigen::Matrix3d::Identity());
    tf_.sendTransform(transforms);
    custom_=nh_.advertise<Cloud>("/qdog/lidar/fused",32);
    pc_=nh_.advertise<sensor_msgs::PointCloud2>("/qdog/cloud_fused",8);
    imu_=nh_.advertise<sensor_msgs::Imu>("/qdog/imu/body",128);
    status_=nh_.advertise<std_msgs::String>("/qdog/sensors/status",1,true);
    timer_=nh_.createTimer(ros::Duration(1),&StaticDualLidar::status,this);
  }

  void imu(const sensor_msgs::Imu::ConstPtr& msg,int i) {
    last_imu_[i]=ros::WallTime::now(); ++imu_count_[i];
    sensor_msgs::Imu raw=*msg; raw.header.frame_id="mid360s_"+names_[i]+"_imu";
    raw.orientation_covariance[0]=-1; raw_imu_[i].publish(raw);
    if(i!=0) return;
    sensor_msgs::Imu out=raw; out.header.frame_id="qdog_imu";
    const Eigen::Vector3d g=R_[0]*Eigen::Vector3d(raw.angular_velocity.x,raw.angular_velocity.y,raw.angular_velocity.z);
    const Eigen::Vector3d a=R_[0]*Eigen::Vector3d(raw.linear_acceleration.x,raw.linear_acceleration.y,raw.linear_acceleration.z)*9.80665;
    out.angular_velocity.x=g.x();out.angular_velocity.y=g.y();out.angular_velocity.z=g.z();
    out.linear_acceleration.x=a.x();out.linear_acceleration.y=a.y();out.linear_acceleration.z=a.z();
    // Driver provides no covariance estimate; leave zero = unknown.
    imu_.publish(out);
  }

  void cloud(const Cloud::ConstPtr& msg,int i) {
    last_cloud_[i]=ros::WallTime::now();++input_[i];
    if (msg->timebase <= last_time_[i] || msg->points.empty() ||
        msg->point_num != msg->points.size()) {
      ++dropped_[i];
      return;
    }
    last_time_[i]=msg->timebase;
    Cloud raw=*msg;raw.header.frame_id="mid360s_"+names_[i]+"_lidar";raw_cloud_[i].publish(raw);
    if (pending_[i].size() == kPairQueueSize) {
      pending_[i].pop_front();
      ++dropped_[i];
    }
    pending_[i].push_back(msg);
    if(!qdog_lidar_bridge::syncReady((ros::WallTime::now()-start_).toSec(), sync_warmup_)) {
      while(pending_[i].size()>1) pending_[i].pop_front();
      return;
    }
    while(!pending_[0].empty()&&!pending_[1].empty()) {
      auto upper=pending_[0].front();auto lower=pending_[1].front();
      const auto decision=qdog_lidar_bridge::decidePair(upper->timebase, lower->timebase, pair_window_);
      skew_=std::abs(qdog_lidar_bridge::timebaseDeltaSec(upper->timebase, lower->timebase));
      if(decision.step==qdog_lidar_bridge::SyncStep::Fuse) {
        pending_[0].pop_front();pending_[1].pop_front();
        publishFused({upper, lower});
      } else {
        pending_[decision.drop_index].pop_front();
        ++unsynced_[decision.drop_index];
      }
    }
  }

  void publishFused(const std::array<Cloud::ConstPtr, 2>& scans) {
    const auto window = qdog_lidar_bridge::causalScanWindow(
        scans[0]->timebase, last_output_tail_, scan_window_ns_);
    if (window.begin >= window.end) {
      ++empty_pairs_;
      return;
    }

    Cloud out;
    out.timebase = window.begin;
    out.header.stamp.fromNSec(out.timebase);
    out.header.frame_id = "base_link";
    out.rsvd[0] = 2;
    out.lidar_id = 0;

    struct Tagged { livox_ros_driver2::CustomPoint p; uint8_t sensor; };
    std::vector<Tagged> data;
    data.reserve(scans[0]->points.size() + scans[1]->points.size());
    std::array<size_t, 2> retained{};
    for (size_t sensor = 0; sensor < scans.size(); ++sensor) {
      const auto& cloud = *scans[sensor];
      const size_t first = data.size();
      for (const auto& src : cloud.points) {
        const uint64_t stamp = cloud.timebase + src.offset_time;
        if (!window.contains(stamp)) {
          ++time_clipped_[sensor];
          continue;
        }
        const Eigen::Vector3d raw(src.x, src.y, src.z);
        if (!raw.allFinite() || raw.squaredNorm() < 0.01) continue;
        ++filter_input_points_[sensor];

        const Eigen::Vector3d p = R_[sensor] * raw + t_[sensor];
        const int self_kind = selfPointKind(p);
        if (self_kind == 1) {
          ++body_filtered_[sensor];
          continue;
        }
        if (self_kind == 2) {
          ++housing_filtered_[sensor];
          continue;
        }
        ++filter_output_points_[sensor];

        auto point = src;
        point.x = p.x();
        point.y = p.y();
        point.z = p.z();
        point.offset_time = static_cast<uint32_t>(stamp - window.begin);
        data.push_back({point, static_cast<uint8_t>(sensor)});
      }
      retained[sensor] = data.size() - first;
    }
    if (!retained[0] || !retained[1]) {
      ++empty_pairs_;
      return;
    }

    const auto by_time = [](const Tagged& a, const Tagged& b) {
      return a.p.offset_time < b.p.offset_time;
    };
    const auto split = data.begin() + retained[0];
    if (!std::is_sorted(data.begin(), split, by_time))
      std::stable_sort(data.begin(), split, by_time);
    if (!std::is_sorted(split, data.end(), by_time))
      std::stable_sort(split, data.end(), by_time);
    std::inplace_merge(data.begin(), split, data.end(), by_time);

    out.point_num=data.size();out.points.reserve(data.size());
    sensor_msgs::PointCloud2 pc;pc.header=out.header;pc.height=1;pc.width=data.size();pc.is_dense=true;
    const char* field_names[]{"x","y","z","intensity","offset_time","line","tag","sensor_id"};
    const uint32_t offsets[]{0,4,8,12,16,20,21,22};
    for(int j=0;j<8;++j){sensor_msgs::PointField f;f.name=field_names[j];f.offset=offsets[j];f.count=1;f.datatype=j<4?7:(j==4?6:2);pc.fields.push_back(f);}
    pc.point_step=24;pc.row_step=pc.point_step*pc.width;pc.data.resize(pc.row_step);
    for(size_t j=0;j<data.size();++j){const auto& d=data[j];out.points.push_back(d.p);uint8_t* dst=&pc.data[j*24];float xyzi[4]{d.p.x,d.p.y,d.p.z,float(d.p.reflectivity)};
      std::memcpy(dst,xyzi,16);std::memcpy(dst+16,&d.p.offset_time,4);dst[20]=d.p.line;dst[21]=d.p.tag;dst[22]=d.sensor;
    }
    last_output_tail_ = window.begin + data.back().p.offset_time;
    custom_.publish(out);
    pc_.publish(pc);
    ++fused_;
  }
  void status(const ros::TimerEvent&) {
    double duration=(ros::WallTime::now()-start_).toSec();std::ostringstream s;
    const bool syncing=(ros::WallTime::now()-start_).toSec()<sync_warmup_;
    s<<"{\"mode\":\"static_only\",\"frame\":\"base_link\",\"axes\":\"X forward, Y left, Z up\",\"imu_source\":\"upper\",\"imu_frame\":\"qdog_imu\",\"imu_units\":\"m/s2,rad/s\",\"imu_origin_status\":\"vendor_nominal_unverified\",\"calibration\":\""<<calibration_<<"\",\"syncing\":"<<(syncing?"true":"false")<<",\"pair_window_ms\":"<<1000*pair_window_<<",\"scan_window_ms\":"<<scan_window_ns_*1e-6<<",\"empty_pairs\":"<<empty_pairs_<<",\"fused_count\":"<<fused_<<",\"fused_hz\":"<<fused_/duration<<",\"pair_skew_ms\":"<<1000*skew_<<",\"sensors\":[";
    for(int i=0;i<2;++i){if(i)s<<",";double age=last_cloud_[i].isZero()?999:(ros::WallTime::now()-last_cloud_[i]).toSec();double imu_age=last_imu_[i].isZero()?999:(ros::WallTime::now()-last_imu_[i]).toSec();s<<"{\"name\":\""<<names_[i]<<"\",\"cloud_age\":"<<age<<",\"imu_age\":"<<imu_age<<",\"cloud_hz\":"<<input_[i]/duration<<",\"imu_hz\":"<<imu_count_[i]/duration<<",\"dropped\":"<<dropped_[i]<<",\"unsynced\":"<<unsynced_[i]<<",\"time_clipped\":"<<time_clipped_[i]<<"}";}
    s<<"],\"self_filter\":{\"enabled\":"<<(self_filter_enabled_?"true":"false")<<",\"geometry\":\"fixed_urdf_solids_only\",\"input_points\":"<<filter_input_points_[0]+filter_input_points_[1]<<",\"output_points\":"<<filter_output_points_[0]+filter_output_points_[1]<<",\"body_removed\":"<<body_filtered_[0]+body_filtered_[1]<<",\"housing_removed\":"<<housing_filtered_[0]+housing_filtered_[1]<<",\"sensors\":[";
    for(int i=0;i<2;++i){if(i)s<<",";s<<"{\"name\":\""<<names_[i]<<"\",\"input_points\":"<<filter_input_points_[i]<<",\"output_points\":"<<filter_output_points_[i]<<",\"body_removed\":"<<body_filtered_[i]<<",\"housing_removed\":"<<housing_filtered_[i]<<"}";}
    s<<"]}}";std_msgs::String msg;msg.data=s.str();status_.publish(msg);
  }
};
int main(int argc,char** argv){ros::init(argc,argv,"qdog_static_dual_lidar");try{StaticDualLidar node;ros::spin();}catch(const std::exception& e){ROS_FATAL("%s",e.what());return 1;}return 0;}
