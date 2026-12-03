/*
 * slam_toolbox
 * Copyright (c) 2008, Willow Garage, Inc.
 * Copyright Work Modifications (c) 2018, Simbe Robotics, Inc.
 * Copyright Work Modifications (c) 2019, Steve Macenski
 *
 * THE WORK (AS DEFINED BELOW) IS PROVIDED UNDER THE TERMS OF THIS CREATIVE
 * COMMONS PUBLIC LICENSE ("CCPL" OR "LICENSE"). THE WORK IS PROTECTED BY
 * COPYRIGHT AND/OR OTHER APPLICABLE LAW. ANY USE OF THE WORK OTHER THAN AS
 * AUTHORIZED UNDER THIS LICENSE OR COPYRIGHT LAW IS PROHIBITED.
 *
 * BY EXERCISING ANY RIGHTS TO THE WORK PROVIDED HERE, YOU ACCEPT AND AGREE TO
 * BE BOUND BY THE TERMS OF THIS LICENSE. THE LICENSOR GRANTS YOU THE RIGHTS
 * CONTAINED HERE IN CONSIDERATION OF YOUR ACCEPTANCE OF SUCH TERMS AND
 * CONDITIONS.
 *
 */

#ifndef SLAM_TOOLBOX__SLAM_TOOLBOX_COMMON_HPP_
#define SLAM_TOOLBOX__SLAM_TOOLBOX_COMMON_HPP_

#include <sys/resource.h>
#include <boost/thread.hpp>
#include <string>
#include <map>
#include <vector>
#include <queue>
#include <cstdlib>
#include <memory>
#include <fstream>
#include <optional>

#include <Eigen/Core>
#include <Eigen/LU>
#include <Eigen/Eigenvalues>

#include "rclcpp/rclcpp.hpp"
#include "message_filters/subscriber.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/create_timer_ros.h"
#include "tf2_ros/message_filter.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/empty.hpp"
#include "afw_interfaces/msg/profiling_slam_map.hpp"
#include "afw_interfaces/msg/profiling_slam_correction.hpp"
#include "afw_interfaces/msg/profiling_slam_scan.hpp"

#include "pluginlib/class_loader.hpp"

#include "slam_toolbox/toolbox_types.hpp"
#include "slam_toolbox/slam_mapper.hpp"
#include "slam_toolbox/snap_utils.hpp"
#include "slam_toolbox/laser_utils.hpp"
#include "slam_toolbox/get_pose_helper.hpp"
#include "slam_toolbox/map_saver.hpp"
#include "slam_toolbox/loop_closure_assistant.hpp"
#include "slam_toolbox/stationary_correction.hpp"

namespace slam_toolbox
{

// dirty, dirty cheat I love
using namespace ::toolbox_types;  // NOLINT
using namespace ::karto;  // NOLINT

class SlamToolbox : public rclcpp::Node
{
public:
  explicit SlamToolbox(rclcpp::NodeOptions);
  SlamToolbox();
  virtual ~SlamToolbox();
  virtual void configure();
  virtual void loadPoseGraphByParams();

protected:
  // threads
  void publishVisualizations();
  void publishTransformLoop(const double & transform_publish_period);

  // setup
  void setParams();
  void setSolver();
  void setROSInterfaces();

  // callbacks
  virtual void laserCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr scan) = 0;
  bool mapCallback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<nav_msgs::srv::GetMap::Request> req,
    std::shared_ptr<nav_msgs::srv::GetMap::Response> res);
  virtual bool serializePoseGraphCallback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<slam_toolbox::srv::SerializePoseGraph::Request> req,
    std::shared_ptr<slam_toolbox::srv::SerializePoseGraph::Response> resp);
  virtual bool deserializePoseGraphCallback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<slam_toolbox::srv::DeserializePoseGraph::Request> req,
    std::shared_ptr<slam_toolbox::srv::DeserializePoseGraph::Response> resp);

  // Loaders
  void loadSerializedPoseGraph(std::unique_ptr<karto::Mapper> &, std::unique_ptr<karto::Dataset> &);
  // Drops the graph and its scans and starts a new map in the same map frame (see the
  // slam_toolbox/reset_map subscription).
  void resetMap();

  // functional bits
  karto::LaserRangeFinder * getLaser(const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan);
  virtual karto::LocalizedRangeScan * addScan(
    karto::LaserRangeFinder * laser, const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan,
    karto::Pose2 & karto_pose);
  karto::LocalizedRangeScan * addScan(karto::LaserRangeFinder * laser, PosedScan & scanWPose);
  // Builds and publishes the map, if anything subscribes to it. With timing, also fills in its
  // map fields (ProfilingSlamMap).
  bool updateMap(afw_interfaces::msg::ProfilingSlamMap * timing = nullptr);
  // Applies pending_extrinsic_seed_ to the solver once the laser exists. Caller holds
  // smapper_mutex_.
  void applyExtrinsicSeed();
  tf2::Stamped<tf2::Transform> setTransformFromPoses(
    const karto::Pose2 & pose,
    const karto::Pose2 & karto_pose, const rclcpp::Time & t,
    const bool & update_reprocessing_transform);
  karto::LocalizedRangeScan * getLocalizedRangeScan(
    karto::LaserRangeFinder * laser,
    const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan,
    karto::Pose2 & karto_pose);
  bool shouldStartWithPoseGraph(
    std::string & filename, geometry_msgs::msg::Pose2D & pose,
    bool & start_at_dock);
  bool shouldProcessScan(
    const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan,
    const karto::Pose2 & sensor_pose);

  // What to do with a scan: add it to the graph, only correct map->odom with it (stationary
  // correction, StationaryCorrection), or nothing. odom_pose is the robot's odom pose; without
  // it, or with stationary_correction off, this is shouldProcessScan: add or skip.
  // CorrectMoving: keyframes (keyframe_radius) cover this place, so the scan only corrects
  // map->odom (correctMovingPose) instead of being added.
  enum class ScanAction {Skip, AddToGraph, CorrectOnly, CorrectMoving};
  ScanAction classifyScan(
    const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan,
    const karto::Pose2 & sensor_pose, const std::optional<karto::Pose2> & odom_pose);
  // A scan classifyScan passed for the graph was not added (addScan returned null, e.g. the
  // sequential heading gate): forget it was accepted, so the next scan tries again rather than
  // waiting for the robot to move on from it.
  void undoScanAcceptance();

  // One stationary correction attempt (classifyScan returned CorrectOnly): matches the scan
  // without adding it and, if the gate accepts it, updates map->odom and /pose and carries the
  // correction over to the next scan added.
  struct StationaryAttempt
  {
    StationaryCorrection::Verdict verdict;
    karto::Pose2 predicted;  // robot pose in the map frame
    karto::Pose2 matched;
    double response{-1.0};
  };
  StationaryAttempt correctStationaryPose(
    karto::LaserRangeFinder * laser, const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan,
    karto::Pose2 & odom_pose);

  // Keyframes (keyframe_radius > 0): a scan that moved enough to be added is added only where
  // no graph scan lies within keyframe_radius and keyframe_heading of its predicted pose, so the
  // graph grows with the area covered, not with the path. Elsewhere it is matched against the
  // nearest graph scans and, if the match passes the gate, corrects map->odom
  // (correctMovingPose). With no correction accepted for keyframe_fallback_distance of path,
  // the scan is added after all.
  bool keyframeCovered(const karto::Pose2 & sensor_pose);
  // Graph scans within radius and keyframe_heading of the scan's predicted pose, counted up to
  // limit.
  std::size_t keyframesNear(const karto::Pose2 & sensor_pose, double radius, std::size_t limit);
  struct MovingAttempt
  {
    bool accepted{false};
    // The match is a ridge (keyframe_ridge_stddev): the scan is to be added instead.
    bool ridge{false};
    karto::Pose2 predicted;  // robot pose in the map frame
    karto::Pose2 matched;
    // The pose applied if accepted: the match, or with keyframe_correction_fusion the match and
    // the prediction weighted by their uncertainties.
    karto::Pose2 applied;
    double response{-1.0};
    // Standard deviation of the match's position along its least and most certain axes (m).
    double major_stddev{0.0};
    double minor_stddev{0.0};
    // Applied across its long axis only (keyframe_correction_ridge_axis_ratio).
    bool ridge_axis{false};
  };
  MovingAttempt correctMovingPose(
    karto::LaserRangeFinder * laser, const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan,
    karto::Pose2 & odom_pose);
  void publishPose(
    const Pose2 & pose,
    const Matrix3 & cov,
    const rclcpp::Time & t);

  // pausing bits
  bool isPaused(const PausedApplication & app);
  bool pauseNewMeasurementsCallback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<slam_toolbox::srv::Pause::Request> req,
    std::shared_ptr<slam_toolbox::srv::Pause::Response> resp);

  // ROS-y-ness
  std::unique_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<tf2_ros::TransformListener> tfL_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tfB_;
  std::unique_ptr<message_filters::Subscriber<sensor_msgs::msg::LaserScan>> scan_filter_sub_;
  std::unique_ptr<tf2_ros::MessageFilter<sensor_msgs::msg::LaserScan>> scan_filter_;
  std::shared_ptr<rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>> sst_;
  std::shared_ptr<rclcpp::Publisher<nav_msgs::msg::MapMetaData>> sstm_;
  std::shared_ptr<rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>> pose_pub_;
  // Where the time of adding scans and of the map update goes, for afw_profiling's bag topics.
  rclcpp::Publisher<afw_interfaces::msg::ProfilingSlamScan>::SharedPtr slam_scan_timing_pub_;
  rclcpp::Publisher<afw_interfaces::msg::ProfilingSlamMap>::SharedPtr slam_map_timing_pub_;
  rclcpp::Publisher<afw_interfaces::msg::ProfilingSlamCorrection>::SharedPtr slam_correction_pub_;
  std::shared_ptr<rclcpp::Service<nav_msgs::srv::GetMap>> ssMap_;
  std::shared_ptr<rclcpp::Service<slam_toolbox::srv::Pause>> ssPauseMeasurements_;
  std::shared_ptr<rclcpp::Service<slam_toolbox::srv::SerializePoseGraph>> ssSerialize_;
  std::shared_ptr<rclcpp::Service<slam_toolbox::srv::DeserializePoseGraph>> ssDesserialize_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr extrinsic_seed_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr extrinsic_reset_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr reset_map_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr pause_sub_;
  // per extrinsic component (x/y, yaw)
  std::vector<rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr> extrinsic_estimate_subs_;
  std::vector<rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr> extrinsic_estimating_pubs_;
  std::vector<rclcpp::TimerBase::SharedPtr> extrinsic_estimating_timers_;

  // Storage for ROS parameters
  std::string odom_frame_, map_frame_, base_frame_, map_name_, scan_topic_;
  bool use_map_saver_;
  bool use_reflectors_;
  rclcpp::Duration transform_timeout_;
  std_msgs::msg::Header scan_header;
  int throttle_scans_, scan_queue_size_;

  double resolution_;
  double position_covariance_scale_;
  double yaw_covariance_scale_;
  bool first_measurement_, enable_interactive_mode_;

  std::unique_ptr<StationaryCorrection> stationary_;

  // Keyframes (keyframeCovered, correctMovingPose).
  double keyframe_radius_{0.0};
  double keyframe_heading_{0.0};
  double keyframe_correction_min_response_{0.0};
  double keyframe_correction_max_translation_{0.0};
  double keyframe_correction_max_heading_{0.0};
  double keyframe_fallback_distance_{0.0};
  double keyframe_correction_distance_{0.0};
  double keyframe_ridge_stddev_{0.0};
  // Fused corrections (keyframe_correction_fusion): the robot pose's uncertainty at the last
  // keyframe added or correction applied, grown by keyframe_fusion_stddev_* per sqrt(m) driven.
  bool keyframe_correction_fusion_{false};
  double keyframe_fusion_stddev_xy_{0.0};
  double keyframe_fusion_stddev_yaw_{0.0};
  double keyframe_correction_gate_chi2_{0.0};
  Eigen::Matrix3d keyframe_fix_covariance_{Eigen::Matrix3d::Identity() * 1e-4};
  // Why the next scan added is added (ProfilingSlamScan::REASON_*), set by classifyScan and
  // correctMovingPose.
  uint8_t keyframe_add_reason_{afw_interfaces::msg::ProfilingSlamScan::REASON_DENSE};
  double keyframe_ridge_ratio_{0.0};
  double keyframe_ridge_hold_distance_{0.0};
  // keyframe_ridge_radius, keyframe_ridge_max_nearby: a ridge scan is added only while fewer
  // graph scans lie this close; 0: always.
  double keyframe_ridge_radius_{0.0};
  int keyframe_ridge_max_nearby_{0};
  // keyframe_correction_ridge_axis_ratio: a match at least this elongated says nothing along its
  // long axis; 0: off.
  double keyframe_correction_ridge_axis_ratio_{0.0};
  // Path left in which scans that moved enough are added without a correction attempt, after a
  // ridge (keyframe_ridge_hold_distance).
  double keyframe_ridge_remaining_{0.0};
  // The standard deviations of a match's position along its least and most certain axes (m).
  static std::pair<double, double> positionStddevs(const karto::Matrix3 & covariance);
  // A ridge (keyframe_ridge_stddev, keyframe_ridge_ratio): uncertain along one axis, as along a
  // corridor, not merely uncertain, as among small scattered objects.
  bool isRidge(double major_stddev, double minor_stddev) const;
  // Path since the last correction attempt (keyframe_correction_distance).
  double keyframe_path_since_attempt_{0.0};
  // Path since the last keyframe added or correction accepted, from the odom poses of the
  // scans classifyScan passed, and the last of those.
  double keyframe_path_since_fix_{0.0};
  std::optional<karto::Pose2> keyframe_last_candidate_;
  std::size_t keyframe_corrections_{0};
  std::size_t keyframe_corrections_accepted_{0};

  // shouldProcessScan bookkeeping (last *sensor* pose/time passed to it)
  karto::Pose2 last_scan_pose_;
  rclcpp::Time last_scan_time_;
  // Their values before the last accepted scan (undoScanAcceptance).
  karto::Pose2 previous_scan_pose_;
  rclcpp::Time previous_scan_time_;
  int scan_ctr_;

  // Book keeping
  std::unique_ptr<mapper_utils::SMapper> smapper_;
  std::unique_ptr<karto::Dataset> dataset_;
  std::map<std::string, laser_utils::LaserMetadata> lasers_;

  // helpers
  std::unique_ptr<laser_utils::LaserAssistant> laser_assistant_;
  std::unique_ptr<pose_utils::GetPoseHelper> pose_helper_;
  std::unique_ptr<map_saver::MapSaver> map_saver_;
  std::unique_ptr<loop_closure_assistant::LoopClosureAssistant> closure_assistant_;
  std::unique_ptr<laser_utils::ScanHolder> scan_holder_;

  // Internal state
  std::vector<std::unique_ptr<boost::thread>> threads_;
  tf2::Transform map_to_odom_;
  boost::mutex map_to_odom_mutex_, smapper_mutex_, pose_mutex_;
  PausedState state_;
  nav_msgs::srv::GetMap::Response map_;
  ProcessType processor_type_;
  std::unique_ptr<karto::Pose2> process_near_pose_;
  tf2::Transform reprocessing_transform_;
  // Lidar extrinsic correction (lidar_frame, see LoopClosureAssistant) not yet given to the
  // solver, and whether the seed topic already delivered its one message. Guarded by
  // smapper_mutex_.
  std::optional<geometry_msgs::msg::Pose> pending_extrinsic_seed_;
  bool extrinsic_seed_received_ = false;
  // Set by resetMap: the first scan of the new map is placed where map->odom puts it, so the map
  // frame stays where it was. Guarded by smapper_mutex_.
  bool place_first_scan_by_map_to_odom_ = false;

  // pluginlib
  pluginlib::ClassLoader<karto::ScanSolver> solver_loader_;
  std::shared_ptr<karto::ScanSolver> solver_;
};

}  // namespace slam_toolbox

#endif   // SLAM_TOOLBOX__SLAM_TOOLBOX_COMMON_HPP_
