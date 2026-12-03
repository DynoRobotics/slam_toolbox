/*
 * slam_toolbox
 * Copyright Work Modifications (c) 2018, Simbe Robotics, Inc.
 * Copyright Work Modifications (c) 2019, Samsung Research America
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

/* Author: Steven Macenski */
#include <algorithm>
#include <memory>
#include <vector>
#include <string>
#include <chrono>
#include <cmath>
#include <limits>
#include <tuple>
#include <utility>
#include <stdexcept>
#include "slam_toolbox/slam_toolbox_common.hpp"
#include "slam_toolbox/serialization.hpp"

namespace slam_toolbox
{

namespace
{
double msSince(const std::chrono::steady_clock::time_point & start)
{
  return std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - start).count();
}

builtin_interfaces::msg::Time wallStamp()
{
  return rclcpp::Clock(RCL_SYSTEM_TIME).now();
}

// Scans and edges in the graph. Caller holds smapper_mutex_.
std::pair<uint32_t, uint32_t> graphSize(const karto::MapperGraph * graph)
{
  if (graph == nullptr) {
    return {0, 0};
  }
  std::size_t scans = 0;
  for (const auto & sensor : graph->GetVertices()) {
    scans += sensor.second.size();
  }
  return {static_cast<uint32_t>(scans), static_cast<uint32_t>(graph->GetEdges().size())};
}
}  // namespace

/*****************************************************************************/
SlamToolbox::SlamToolbox()
: SlamToolbox(rclcpp::NodeOptions())
/*****************************************************************************/
{
}

/*****************************************************************************/
SlamToolbox::SlamToolbox(rclcpp::NodeOptions options)
: Node("slam_toolbox", "", options),
  solver_loader_("slam_toolbox", "karto::ScanSolver"),
  processor_type_(PROCESS),
  first_measurement_(true),
  process_near_pose_(nullptr),
  transform_timeout_(rclcpp::Duration::from_seconds(0.5)),
  last_scan_time_(rclcpp::Time(0.)),
  scan_ctr_(0)
/*****************************************************************************/
{
  smapper_ = std::make_unique<mapper_utils::SMapper>();
  dataset_ = std::make_unique<Dataset>();
}

/*****************************************************************************/
void SlamToolbox::configure()
/*****************************************************************************/
{
  setParams();
  setROSInterfaces();
  setSolver();

  laser_assistant_ = std::make_unique<laser_utils::LaserAssistant>(
    shared_from_this(), tf_.get(), base_frame_);
  pose_helper_ = std::make_unique<pose_utils::GetPoseHelper>(
    tf_.get(), base_frame_, odom_frame_);
  scan_holder_ = std::make_unique<laser_utils::ScanHolder>(lasers_);
  if (use_map_saver_) {
    map_saver_ = std::make_unique<map_saver::MapSaver>(shared_from_this(),
        map_name_);
  }
  closure_assistant_ =
    std::make_unique<loop_closure_assistant::LoopClosureAssistant>(
    shared_from_this(), smapper_->getMapper(), scan_holder_.get(),
    state_, processor_type_, tf_.get());
  reprocessing_transform_.setIdentity();

  // Lidar extrinsic calibration seed and reset (optimize_sensor_extrinsics), each a correction
  // of the nominal TF mount expressed in lidar_frame, as published on
  // slam_toolbox/sensor_extrinsic_calibration. The parameter is the initial seed; the first
  // message on the latched seed topic (a persisted calibration) replaces it, later ones are
  // ignored so they never fight the live estimate. A reset sets the estimate back to the nominal.
  // Either one arriving after mapping started moves the estimate in place; the next solve
  // starts from there.
  const std::vector<double> seed = this->declare_parameter(
    "sensor_extrinsic_seed", std::vector<double>{0.0, 0.0, 0.0});
  if (seed.size() != 3) {
    throw std::runtime_error("sensor_extrinsic_seed must be [x, y, yaw]");
  }
  geometry_msgs::msg::Pose seed_pose;
  seed_pose.position.x = seed[0];
  seed_pose.position.y = seed[1];
  seed_pose.orientation.z = std::sin(seed[2] / 2.0);
  seed_pose.orientation.w = std::cos(seed[2] / 2.0);
  pending_extrinsic_seed_ = seed_pose;
  extrinsic_seed_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
    "slam_toolbox/sensor_extrinsic_seed", rclcpp::QoS(1).transient_local(),
    [this](const geometry_msgs::msg::PoseStamped & msg) {
      boost::mutex::scoped_lock lock(smapper_mutex_);
      if (extrinsic_seed_received_) {
        return;
      }
      extrinsic_seed_received_ = true;
      pending_extrinsic_seed_ = msg.pose;
      applyExtrinsicSeed();
    });
  // Whether the extrinsic's x/y and its yaw keep being learned (estimate_sensor_extrinsic_xy,
  // _yaw, then the latest message on each latched request topic) or stay as they are; they are
  // used either way. Each state is latched and republished every second.
  for (const auto & [component, suffix] : {
      std::pair{karto::ScanSolver::SensorOffsetXY, "xy"},
      std::pair{karto::ScanSolver::SensorOffsetYaw, "yaw"}})
  {
    auto pub = this->create_publisher<std_msgs::msg::Bool>(
      std::string("slam_toolbox/sensor_extrinsic_estimating_") + suffix,
      rclcpp::QoS(1).transient_local());
    const auto publish_estimating = [this, pub, component = component] {
        std_msgs::msg::Bool msg;
        msg.data = solver_->GetSensorOffsetEstimation(component);
        pub->publish(msg);
      };
    extrinsic_estimating_pubs_.push_back(pub);
    extrinsic_estimate_subs_.push_back(this->create_subscription<std_msgs::msg::Bool>(
        std::string("slam_toolbox/sensor_extrinsic_estimate_") + suffix,
        rclcpp::QoS(1).transient_local(),
        [this, publish_estimating, component = component, name = std::string(suffix)](
          const std_msgs::msg::Bool & msg) {
          boost::mutex::scoped_lock lock(smapper_mutex_);
          if (solver_->SetSensorOffsetEstimation(component, msg.data)) {
            RCLCPP_INFO(get_logger(), "Lidar extrinsic %s estimation %s", name.c_str(),
              msg.data ? "on" : "off");
          } else {
            RCLCPP_WARN(get_logger(), "Lidar extrinsic %s estimation request ignored: "
              "optimize_sensor_extrinsics is off", name.c_str());
          }
          publish_estimating();
        }));
    extrinsic_estimating_timers_.push_back(
      this->create_wall_timer(std::chrono::seconds(1), publish_estimating));
  }
  extrinsic_reset_sub_ = this->create_subscription<std_msgs::msg::Empty>(
    "slam_toolbox/sensor_extrinsic_reset", 10, [this](const std_msgs::msg::Empty &) {
      RCLCPP_INFO(get_logger(), "Resetting the lidar extrinsic estimate to the nominal mount");
      boost::mutex::scoped_lock lock(smapper_mutex_);
      pending_extrinsic_seed_ = geometry_msgs::msg::Pose();
      applyExtrinsicSeed();
    });
  // Starts a new map from the next scan without a restart (the operator panel's "Reset map").
  // The pose and the map frame stay as they are, so what is stored in map coordinates (work
  // areas, paths) still fits; the learned lidar extrinsic is kept.
  reset_map_sub_ = this->create_subscription<std_msgs::msg::Empty>(
    "slam_toolbox/reset_map", 10, [this](const std_msgs::msg::Empty &) {resetMap();});
  // Set-style counterpart to the pause_new_measurements toggle service: latched,
  // so repeats are harmless and a restarted slam_toolbox picks up the current
  // state. Scans keep arriving while paused, so map->odom keeps being stamped.
  pause_sub_ = this->create_subscription<std_msgs::msg::Bool>(
    "slam_toolbox/pause", rclcpp::QoS(1).transient_local(),
    [this](const std_msgs::msg::Bool & msg) {
      if (msg.data != isPaused(NEW_MEASUREMENTS)) {
        RCLCPP_INFO(get_logger(), "SlamToolbox: %s",
          msg.data ? "pause taking new measurements." : "actively taking new measurements.");
      }
      state_.set(NEW_MEASUREMENTS, msg.data);
      this->set_parameter({"paused_new_measurements", msg.data});
    });

  double transform_publish_period = 0.05;
  transform_publish_period =
    this->declare_parameter("transform_publish_period",
      transform_publish_period);
  threads_.push_back(std::make_unique<boost::thread>(
      boost::bind(&SlamToolbox::publishTransformLoop,
      this, transform_publish_period)));
  threads_.push_back(std::make_unique<boost::thread>(
      boost::bind(&SlamToolbox::publishVisualizations, this)));
}

/*****************************************************************************/
SlamToolbox::~SlamToolbox()
/*****************************************************************************/
{
  for (int i = 0; i != threads_.size(); i++) {
    threads_[i]->join();
  }

  smapper_.reset();
  dataset_.reset();
  closure_assistant_.reset();
  map_saver_.reset();
  pose_helper_.reset();
  laser_assistant_.reset();
  scan_holder_.reset();
  solver_.reset();
}

/*****************************************************************************/
void SlamToolbox::setSolver()
/*****************************************************************************/
{
  // Set solver to be used in loop closure
  std::string solver_plugin = std::string("solver_plugins::CeresSolver");
  solver_plugin = this->declare_parameter("solver_plugin", solver_plugin);

  try {
    solver_ = solver_loader_.createSharedInstance(solver_plugin);
    RCLCPP_INFO(get_logger(), "Using solver plugin %s",
      solver_plugin.c_str());
    solver_->Configure(shared_from_this());
  } catch (const pluginlib::PluginlibException & ex) {
    RCLCPP_FATAL(get_logger(), "Failed to create %s, is it "
      "registered and built? Exception: %s.", solver_plugin.c_str(), ex.what());
    exit(1);
  }
  smapper_->getMapper()->SetScanSolver(solver_.get());
}

/*****************************************************************************/
void SlamToolbox::setParams()
/*****************************************************************************/
{
  map_to_odom_.setIdentity();
  odom_frame_ = std::string("odom");
  odom_frame_ = this->declare_parameter("odom_frame", odom_frame_);

  map_frame_ = std::string("map");
  map_frame_ = this->declare_parameter("map_frame", map_frame_);

  base_frame_ = std::string("base_footprint");
  base_frame_ = this->declare_parameter("base_frame", base_frame_);

  resolution_ = 0.05;
  resolution_ = this->declare_parameter("resolution", resolution_);
  if (resolution_ <= 0.0) {
    RCLCPP_WARN(this->get_logger(),
      "You've set resolution of map to be zero or negative,"
      "this isn't allowed so it will be set to default value 0.05.");
    resolution_ = 0.05;
  }
  map_name_ = std::string("/map");
  map_name_ = this->declare_parameter("map_name", map_name_);

  use_map_saver_ = true;
  use_map_saver_ = this->declare_parameter("use_map_saver", use_map_saver_);

  scan_topic_ = std::string("/scan");
  scan_topic_ = this->declare_parameter("scan_topic", scan_topic_);

  // Read the scan's intensities as reflector marker weights (REFLECTOR_SLAM.md).
  // Also declared by SMapper::configure, which reads it for matching.
  use_reflectors_ = false;
  if (!this->has_parameter("use_reflectors")) {
    this->declare_parameter("use_reflectors", use_reflectors_);
  }
  this->get_parameter("use_reflectors", use_reflectors_);

  scan_queue_size_ = 1.0;
  scan_queue_size_ = this->declare_parameter("scan_queue_size", scan_queue_size_);

  throttle_scans_ = 1;
  throttle_scans_ = this->declare_parameter("throttle_scans", throttle_scans_);
  if (throttle_scans_ == 0) {
    RCLCPP_WARN(this->get_logger(),
      "You've set throttle_scans to be zero,"
      "this isn't allowed so it will be set to default value 1.");
    throttle_scans_ = 1;
  }
  position_covariance_scale_ = 1.0;
  position_covariance_scale_ = this->declare_parameter("position_covariance_scale", position_covariance_scale_);

  yaw_covariance_scale_ = 1.0;
  yaw_covariance_scale_ = this->declare_parameter("yaw_covariance_scale", yaw_covariance_scale_);

  enable_interactive_mode_ = false;
  enable_interactive_mode_ = this->declare_parameter("enable_interactive_mode",
      enable_interactive_mode_);

  // Stationary correction (stationary_correction.hpp).
  StationaryCorrectionParams stationary;
  stationary.enabled = this->declare_parameter("stationary_correction", false);
  stationary.interval = this->declare_parameter("stationary_correction_interval", 2.0);
  stationary.max_speed = this->declare_parameter("stationary_max_speed", 0.002);
  stationary.max_drift_rate = this->declare_parameter("stationary_max_drift_rate", 0.01);
  stationary.heading_floor =
    this->declare_parameter("stationary_correction_heading_floor", 0.0087);
  stationary.heading_cap = this->declare_parameter("stationary_correction_heading_cap", 0.175);
  stationary.max_translation =
    this->declare_parameter("stationary_correction_max_translation", 0.08);
  stationary.translation_per_meter =
    this->declare_parameter("stationary_correction_translation_per_meter", 0.1);
  stationary.agree_heading =
    this->declare_parameter("stationary_correction_agree_heading", 0.0052);
  stationary.agree_translation =
    this->declare_parameter("stationary_correction_agree_translation", 0.0);
  stationary.min_response = this->declare_parameter("stationary_correction_min_response", 0.05);
  stationary_ = std::make_unique<StationaryCorrection>(stationary);

  // Keyframes (keyframeCovered): 0 adds every scan that moved enough, as before.
  keyframe_radius_ = this->declare_parameter("keyframe_radius", 0.0);
  keyframe_heading_ = this->declare_parameter("keyframe_heading", 0.785);
  keyframe_correction_min_response_ =
    this->declare_parameter("keyframe_correction_min_response", 0.3);
  keyframe_correction_max_translation_ =
    this->declare_parameter("keyframe_correction_max_translation", 0.1);
  keyframe_correction_max_heading_ =
    this->declare_parameter("keyframe_correction_max_heading", 0.035);
  keyframe_fallback_distance_ = this->declare_parameter("keyframe_fallback_distance", 1.0);
  // Path between correction attempts in covered places; 0 tries every scan that moved enough.
  keyframe_correction_distance_ = this->declare_parameter("keyframe_correction_distance", 0.0);
  // A correction match whose position is less certain than this along some axis (m) is a ridge,
  // e.g. along a corridor: the scan is added as a keyframe instead; 0: never.
  keyframe_ridge_stddev_ = this->declare_parameter("keyframe_ridge_stddev", 0.0);
  // ...and at least this many times less certain along it than across it; 0: any shape.
  keyframe_ridge_ratio_ = this->declare_parameter("keyframe_ridge_ratio", 0.0);
  // After a ridge, scans are added without a correction attempt for this much path, renewed by
  // every scan added there that is a ridge itself: one match per scan along a corridor.
  keyframe_ridge_hold_distance_ = this->declare_parameter("keyframe_ridge_hold_distance", 0.0);
  // A ridge scan, or one in the hold after it, is added only while fewer than
  // keyframe_ridge_max_nearby graph scans lie within keyframe_ridge_radius (m, and
  // keyframe_heading); past that it is corrected as any other. The first passes along a corridor
  // build a dense graph; later ones do not grow it. 0: added on every pass.
  keyframe_ridge_radius_ = this->declare_parameter("keyframe_ridge_radius", 0.5);
  keyframe_ridge_max_nearby_ = this->declare_parameter("keyframe_ridge_max_nearby", 0);
  // Fused corrections: apply the match and the prediction weighted by their uncertainties, so a
  // match uncertain along a corridor corrects across it and leaves the position along it to
  // odometry. The prediction's uncertainty grows by these per sqrt(m) driven since the last fix.
  // A match outside both uncertainties together beyond this chi^2 (3 dof) is rejected, in place
  // of keyframe_correction_max_*; 0: those limits.
  keyframe_correction_fusion_ = this->declare_parameter("keyframe_correction_fusion", false);
  keyframe_fusion_stddev_xy_ = this->declare_parameter("keyframe_fusion_stddev_xy", 0.07);
  keyframe_fusion_stddev_yaw_ = this->declare_parameter("keyframe_fusion_stddev_yaw", 0.05);
  keyframe_correction_gate_chi2_ =
    this->declare_parameter("keyframe_correction_gate_chi2", 0.0);
  // A fused correction whose match is at least this elongated (major / minor position stddev)
  // corrects only across its long axis and in heading: along a featureless wall the match is the
  // prediction plus a one-sided offset, and a fraction of it per correction walks the pose along
  // the wall. 0: the match's own covariance in every direction.
  keyframe_correction_ridge_axis_ratio_ =
    this->declare_parameter("keyframe_correction_ridge_axis_ratio", 0.0);

  double tmp_val = 0.5;
  tmp_val = this->declare_parameter("transform_timeout", tmp_val);
  transform_timeout_ = rclcpp::Duration::from_seconds(tmp_val);

  bool debug = false;
  debug = this->declare_parameter("debug_logging", debug);
  if (debug) {
    rcutils_ret_t rtn = rcutils_logging_set_logger_level("logger_name",
        RCUTILS_LOG_SEVERITY_DEBUG);
  }

  smapper_->configure(shared_from_this());
  this->declare_parameter("paused_new_measurements",rclcpp::ParameterType::PARAMETER_BOOL);
  this->set_parameter({"paused_new_measurements", false});
}

/*****************************************************************************/
void SlamToolbox::setROSInterfaces()
/*****************************************************************************/
{
  double tmp_val = 30.;
  tmp_val = this->declare_parameter("tf_buffer_duration", tmp_val);
  tf_ = std::make_unique<tf2_ros::Buffer>(this->get_clock(),
      tf2::durationFromSec(tmp_val));
  auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
    get_node_base_interface(),
    get_node_timers_interface());
  tf_->setCreateTimerInterface(timer_interface);
  tfL_ = std::make_unique<tf2_ros::TransformListener>(*tf_);
  tfB_ = std::make_unique<tf2_ros::TransformBroadcaster>(shared_from_this());

  pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "pose", 10);
  slam_scan_timing_pub_ = this->create_publisher<afw_interfaces::msg::ProfilingSlamScan>(
    "/profiling/slam_scans", 10);
  slam_map_timing_pub_ = this->create_publisher<afw_interfaces::msg::ProfilingSlamMap>(
    "/profiling/slam_map", 10);
  slam_correction_pub_ = this->create_publisher<afw_interfaces::msg::ProfilingSlamCorrection>(
    "/profiling/slam_corrections", 10);
  sst_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
    map_name_, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  sstm_ = this->create_publisher<nav_msgs::msg::MapMetaData>(
    map_name_ + "_metadata",
    rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  ssMap_ = this->create_service<nav_msgs::srv::GetMap>("slam_toolbox/dynamic_map",
      std::bind(&SlamToolbox::mapCallback, this, std::placeholders::_1,
      std::placeholders::_2, std::placeholders::_3));
  ssPauseMeasurements_ = this->create_service<slam_toolbox::srv::Pause>(
    "slam_toolbox/pause_new_measurements",
    std::bind(&SlamToolbox::pauseNewMeasurementsCallback,
    this, std::placeholders::_1,
    std::placeholders::_2, std::placeholders::_3));
  ssSerialize_ = this->create_service<slam_toolbox::srv::SerializePoseGraph>(
    "slam_toolbox/serialize_map",
    std::bind(&SlamToolbox::serializePoseGraphCallback, this,
    std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
  ssDesserialize_ = this->create_service<slam_toolbox::srv::DeserializePoseGraph>(
    "slam_toolbox/deserialize_map",
    std::bind(&SlamToolbox::deserializePoseGraphCallback, this,
    std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));

  scan_filter_sub_ =
    std::make_unique<message_filters::Subscriber<sensor_msgs::msg::LaserScan>>(
    shared_from_this().get(), scan_topic_, rmw_qos_profile_sensor_data);
  scan_filter_ =
    std::make_unique<tf2_ros::MessageFilter<sensor_msgs::msg::LaserScan>>(
    *scan_filter_sub_, *tf_, odom_frame_, scan_queue_size_, shared_from_this(),
    tf2::durationFromSec(transform_timeout_.seconds()));
  scan_filter_->registerCallback(
    std::bind(&SlamToolbox::laserCallback, this, std::placeholders::_1));
}

/*****************************************************************************/
void SlamToolbox::publishTransformLoop(
  const double & transform_publish_period)
/*****************************************************************************/
{
  if (transform_publish_period == 0) {
    return;
  }

  rclcpp::Rate r(1.0 / transform_publish_period);
  while (rclcpp::ok()) {
    {
      boost::mutex::scoped_lock lock(map_to_odom_mutex_);
      rclcpp::Time scan_timestamp = scan_header.stamp;
      // Avoid publishing tf with initial 0.0 scan timestamp
      if (scan_timestamp.seconds() > 0.0 && !scan_header.frame_id.empty()) {
        geometry_msgs::msg::TransformStamped msg;
        msg.transform = tf2::toMsg(map_to_odom_);
        msg.child_frame_id = odom_frame_;
        msg.header.frame_id = map_frame_;
        msg.header.stamp = scan_timestamp + transform_timeout_;
        tfB_->sendTransform(msg);
      }
    }
    r.sleep();
  }
}

/*****************************************************************************/
void SlamToolbox::publishVisualizations()
/*****************************************************************************/
{
  nav_msgs::msg::OccupancyGrid & og = map_.map;
  og.info.resolution = resolution_;
  og.info.origin.position.x = 0.0;
  og.info.origin.position.y = 0.0;
  og.info.origin.position.z = 0.0;
  og.info.origin.orientation.x = 0.0;
  og.info.origin.orientation.y = 0.0;
  og.info.origin.orientation.z = 0.0;
  og.info.origin.orientation.w = 1.0;
  og.header.frame_id = map_frame_;

  double map_update_interval = 10;
  map_update_interval = this->declare_parameter("map_update_interval",
      map_update_interval);
  rclcpp::Rate r(1.0 / map_update_interval);

  while (rclcpp::ok()) {
    afw_interfaces::msg::ProfilingSlamMap timing;
    timing.map_ms = timing.map_held_ms = timing.graph_ms = timing.map_lock_wait_ms =
      timing.graph_lock_wait_ms = std::numeric_limits<float>::quiet_NaN();
    updateMap(&timing);
    if (!isPaused(VISUALIZING_GRAPH)) {
      const auto waiting = std::chrono::steady_clock::now();
      boost::mutex::scoped_lock lock(smapper_mutex_);
      timing.graph_lock_wait_ms = static_cast<float>(msSince(waiting));
      const auto start = std::chrono::steady_clock::now();
      closure_assistant_->publishGraph();
      timing.graph_ms = static_cast<float>(msSince(start));
      timing.graph_scans = graphSize(smapper_->getMapper()->GetGraph()).first;
    }
    timing.header.stamp = wallStamp();
    slam_map_timing_pub_->publish(timing);
    r.sleep();
  }
}

/*****************************************************************************/
void SlamToolbox::loadPoseGraphByParams()
/*****************************************************************************/
{
  std::string filename;
  geometry_msgs::msg::Pose2D pose;
  bool dock = false;
  if (shouldStartWithPoseGraph(filename, pose, dock)) {
    std::shared_ptr<slam_toolbox::srv::DeserializePoseGraph::Request> req =
      std::make_shared<slam_toolbox::srv::DeserializePoseGraph::Request>();
    std::shared_ptr<slam_toolbox::srv::DeserializePoseGraph::Response> resp =
      std::make_shared<slam_toolbox::srv::DeserializePoseGraph::Response>();
    req->initial_pose = pose;
    req->filename = filename;
    if (dock) {
      req->match_type =
        slam_toolbox::srv::DeserializePoseGraph::Request::START_AT_FIRST_NODE;
    } else {
      req->match_type =
        slam_toolbox::srv::DeserializePoseGraph::Request::START_AT_GIVEN_POSE;
    }

    deserializePoseGraphCallback(nullptr, req, resp);
  }
}

/*****************************************************************************/
bool SlamToolbox::shouldStartWithPoseGraph(
  std::string & filename,
  geometry_msgs::msg::Pose2D & pose, bool & start_at_dock)
/*****************************************************************************/
{
  // if given a map to load at run time, do it.
  this->declare_parameter("map_file_name", std::string(""));
  auto map_start_pose = this->declare_parameter("map_start_pose",rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY);
  auto map_start_at_dock = this->declare_parameter("map_start_at_dock",rclcpp::ParameterType::PARAMETER_BOOL);
  filename = this->get_parameter("map_file_name").as_string();
  if (!filename.empty()) {
    std::vector<double> read_pose;
    if (map_start_pose.get_type() != rclcpp::ParameterType::PARAMETER_NOT_SET) {
      read_pose = map_start_pose.get<std::vector<double>>();
      start_at_dock = false;
      if (read_pose.size() != 3) {
        RCLCPP_ERROR(get_logger(), "LocalizationSlamToolbox: Incorrect "
          "number of arguments for map starting pose. Must be in format: "
          "[x, y, theta]. Starting at the origin");
        pose.x = 0.;
        pose.y = 0.;
        pose.theta = 0.;
      } else {
        pose.x = read_pose[0];
        pose.y = read_pose[1];
        pose.theta = read_pose[2];
      }
    } else if (map_start_at_dock.get_type() != rclcpp::ParameterType::PARAMETER_NOT_SET) {
      start_at_dock = map_start_at_dock.get<bool>();
    } else {
      RCLCPP_ERROR(get_logger(), "LocalizationSlamToolbox: Map starting "
          "pose not specified. Set either map_start_pose or map_start_at_dock.");
      return false;
    }

    return true;
  }

  return false;
}

/*****************************************************************************/
LaserRangeFinder * SlamToolbox::getLaser(
  const
  sensor_msgs::msg::LaserScan::ConstSharedPtr & scan)
/*****************************************************************************/
{
  const std::string & frame = scan->header.frame_id;
  if (lasers_.find(frame) == lasers_.end()) {
    boost::mutex::scoped_lock lock(smapper_mutex_);
    try {
      lasers_[frame] = laser_assistant_->toLaserMetadata(*scan);
      dataset_->Add(lasers_[frame].getLaser(), true);
    } catch (tf2::TransformException & e) {
      RCLCPP_ERROR(get_logger(), "Failed to compute laser pose, "
        "aborting initialization (%s)", e.what());
      return nullptr;
    }
    // Start the extrinsic estimate from the seed right away, so the very first scans use it.
    applyExtrinsicSeed();
    LaserRangeFinder * laser = lasers_[frame].getLaser();
    Pose2 estimate;
    if (solver_->InitializeSensorOffset(
        laser->GetName().ToString(), laser->GetOffsetPose(), estimate))
    {
      laser->SetOffsetPose(estimate);
    }
    closure_assistant_->updateExtrinsicCalibration();
  }

  return lasers_[frame].getLaser();
}

/*****************************************************************************/
void SlamToolbox::applyExtrinsicSeed()
/*****************************************************************************/
{
  // Converting from lidar_frame needs its TF, so wait for the laser; getLaser applies it then.
  if (!pending_extrinsic_seed_ || lasers_.empty()) {
    return;
  }
  Pose2 correction;
  if (!closure_assistant_->toSolverCorrection(*pending_extrinsic_seed_, correction)) {
    return;
  }
  pending_extrinsic_seed_.reset();
  if (solver_->SetSensorOffsetCorrection(correction)) {
    smapper_->getMapper()->ApplySensorOffsetCorrections();
    closure_assistant_->updateExtrinsicCalibration();
  }
}

/*****************************************************************************/
bool SlamToolbox::updateMap(afw_interfaces::msg::ProfilingSlamMap * timing)
/*****************************************************************************/
{
  if (sst_->get_subscription_count() == 0) {
    return true;
  }
  // Building traces every reading of every scan: seconds on a large map. Only copying what it
  // needs holds the mapper, so scans do not wait for the build.
  double held_ms = 0.0, wait_ms = 0.0;
  mapper_utils::SMapper::MapSnapshot snapshot;
  nav_msgs::msg::OccupancyGrid map;
  {
    const auto waiting = std::chrono::steady_clock::now();
    boost::mutex::scoped_lock lock(smapper_mutex_);
    const auto start = std::chrono::steady_clock::now();
    wait_ms += msSince(waiting);
    snapshot = smapper_->snapshotMap();
    // Frame and resolution; toNavMap sizes the grid.
    map.header = map_.map.header;
    map.info = map_.map.info;
    map.info.width = map.info.height = 0;
    if (timing) {
      timing->graph_scans = graphSize(smapper_->getMapper()->GetGraph()).first;
    }
    held_ms += msSince(start);
  }

  const auto building = std::chrono::steady_clock::now();
  std::unique_ptr<OccupancyGrid> occ_grid(
    mapper_utils::SMapper::buildOccupancyGrid(snapshot, resolution_));
  if (!occ_grid) {
    return false;
  }
  vis_utils::toNavMap(occ_grid.get(), map);
  map.header.stamp = scan_header.stamp;
  const double build_ms = msSince(building);

  {
    const auto waiting = std::chrono::steady_clock::now();
    boost::mutex::scoped_lock lock(smapper_mutex_);
    const auto start = std::chrono::steady_clock::now();
    wait_ms += msSince(waiting);
    // Reset meanwhile: this is the old map, and resetMap has published the cleared one.
    if (smapper_->generation() != snapshot.generation) {
      return true;
    }
    map_.map = map;
    held_ms += msSince(start);
  }

  // publish map as current
  const nav_msgs::msg::MapMetaData info = map.info;
  sst_->publish(std::make_unique<nav_msgs::msg::OccupancyGrid>(std::move(map)));
  sstm_->publish(std::make_unique<nav_msgs::msg::MapMetaData>(info));
  if (timing) {
    timing->map_lock_wait_ms = static_cast<float>(wait_ms);
    timing->map_held_ms = static_cast<float>(held_ms);
    timing->map_ms = static_cast<float>(build_ms);
    timing->map_width = info.width;
    timing->map_height = info.height;
  }
  return true;
}

/*****************************************************************************/
tf2::Stamped<tf2::Transform> SlamToolbox::setTransformFromPoses(
  const Pose2 & corrected_pose,
  const Pose2 & odom_pose,
  const rclcpp::Time & t,
  const bool & update_reprocessing_transform)
/*****************************************************************************/
{
  // Compute the map->odom transform
  tf2::Stamped<tf2::Transform> odom_to_map;
  tf2::Quaternion q(0., 0., 0., 1.0);
  q.setRPY(0., 0., corrected_pose.GetHeading());
  tf2::Stamped<tf2::Transform> base_to_map(
    tf2::Transform(q, tf2::Vector3(corrected_pose.GetX(),
    corrected_pose.GetY(), 0.0)).inverse(), tf2_ros::fromMsg(t), base_frame_);
  try {
    geometry_msgs::msg::TransformStamped base_to_map_msg, odom_to_map_msg;

    // https://github.com/ros2/geometry2/issues/176
    // not working for some reason...
    // base_to_map_msg = tf2::toMsg(base_to_map);
    base_to_map_msg.header.stamp = tf2_ros::toMsg(base_to_map.stamp_);
    base_to_map_msg.header.frame_id = base_to_map.frame_id_;
    base_to_map_msg.transform.translation.x = base_to_map.getOrigin().getX();
    base_to_map_msg.transform.translation.y = base_to_map.getOrigin().getY();
    base_to_map_msg.transform.translation.z = base_to_map.getOrigin().getZ();
    base_to_map_msg.transform.rotation = tf2::toMsg(base_to_map.getRotation());

    odom_to_map_msg = tf_->transform(base_to_map_msg, odom_frame_);
    tf2::fromMsg(odom_to_map_msg, odom_to_map);
  } catch (tf2::TransformException & e) {
    RCLCPP_ERROR(get_logger(), "Transform from base_link to odom failed: %s",
      e.what());
    return odom_to_map;
  }

  // if we're continuing a previous session, we need to
  // estimate the homogenous transformation between the old and new
  // odometry frames and transform the new session
  // into the older session's frame
  if (update_reprocessing_transform) {
    tf2::Transform odom_to_base_serialized = base_to_map.inverse();
    tf2::Quaternion q1(0., 0., 0., 1.0);
    q1.setRPY(0., 0., tf2::getYaw(odom_to_base_serialized.getRotation()));
    odom_to_base_serialized.setRotation(q1);
    tf2::Transform odom_to_base_current = smapper_->toTfPose(odom_pose);
    reprocessing_transform_ =
      odom_to_base_serialized * odom_to_base_current.inverse();
  }

  // set map to odom for our transformation thread to publish
  boost::mutex::scoped_lock lock(map_to_odom_mutex_);
  map_to_odom_ = tf2::Transform(tf2::Quaternion(odom_to_map.getRotation() ),
      tf2::Vector3(odom_to_map.getOrigin() ) ).inverse();

  return odom_to_map;
}

/*****************************************************************************/
LocalizedRangeScan * SlamToolbox::getLocalizedRangeScan(
  LaserRangeFinder * laser,
  const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan,
  Pose2 & odom_pose)
/*****************************************************************************/
{
  // Create a vector of doubles for lib
  std::vector<kt_double> readings = laser_utils::scanToReadings(
    *scan, lasers_[scan->header.frame_id].isInverted());

  // transform by the reprocessing transform
  tf2::Transform pose_original = smapper_->toTfPose(odom_pose);
  tf2::Transform tf_pose_transformed = reprocessing_transform_ * pose_original;
  Pose2 transformed_pose = smapper_->toKartoPose(tf_pose_transformed);

  // create localized range scan
  LocalizedRangeScan * range_scan = new LocalizedRangeScan(
    laser->GetName(), readings);
  if (use_reflectors_) {
    range_scan->SetReflectorWeights(
      laser_utils::scanToReflectorWeights(*scan, lasers_[scan->header.frame_id].isInverted()));
  }
  range_scan->SetOdometricPose(transformed_pose);
  range_scan->SetCorrectedPose(transformed_pose);
  range_scan->SetTime(rclcpp::Time(scan->header.stamp).nanoseconds()/1.e9);
  return range_scan;
}

/*****************************************************************************/
bool SlamToolbox::shouldProcessScan(
  const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan,
  const Pose2 & sensor_pose)
/*****************************************************************************/
{
  return classifyScan(scan, sensor_pose, std::nullopt) == ScanAction::AddToGraph;
}

/*****************************************************************************/
SlamToolbox::ScanAction SlamToolbox::classifyScan(
  const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan,
  const Pose2 & sensor_pose, const std::optional<Pose2> & odom_pose)
/*****************************************************************************/
{
  scan_ctr_++;
  const bool stationary_correction = odom_pose && stationary_ && stationary_->params().enabled;
  keyframe_add_reason_ = keyframe_radius_ > 0.0 ?
    afw_interfaces::msg::ProfilingSlamScan::REASON_NEW_AREA :
    afw_interfaces::msg::ProfilingSlamScan::REASON_DENSE;

  // we are in a paused mode, reject incomming information
  if (isPaused(NEW_MEASUREMENTS)) {
    if (stationary_correction) {
      stationary_->interrupt();
    }
    return ScanAction::Skip;
  }

  // we give it a pass on the first measurement to get the ball rolling
  if (first_measurement_) {
    last_scan_time_ = scan->header.stamp;
    last_scan_pose_ = sensor_pose;
    first_measurement_ = false;
    return ScanAction::AddToGraph;
  }

  // throttled out
  if ((scan_ctr_ % throttle_scans_) != 0) {
    return ScanAction::Skip;
  }

  // give odometry/localization a few scans to stabilize after (re)start
  if (scan_ctr_ < 5) {
    return ScanAction::Skip;
  }

  // Standing still: nothing is added (not even by the time rule), drift cannot count as having
  // turned, and map->odom is corrected instead.
  const double t = rclcpp::Time(scan->header.stamp).seconds();
  if (stationary_correction && stationary_->isStationary(*odom_pose, t)) {
    return stationary_->attemptDue(t) ? ScanAction::CorrectOnly : ScanAction::Skip;
  }

  // single source of truth: same time/heading/distance OR check karto uses internally
  const double time_interval =
    (rclcpp::Time(scan->header.stamp) - last_scan_time_).seconds();
  if (!smapper_->getMapper()->HasMovedEnough(sensor_pose, last_scan_pose_, time_interval)) {
    return ScanAction::Skip;
  }

  previous_scan_pose_ = last_scan_pose_;
  previous_scan_time_ = last_scan_time_;
  last_scan_pose_ = sensor_pose;
  last_scan_time_ = scan->header.stamp;

  if (keyframe_radius_ > 0.0 && odom_pose) {
    double step = 0.0;
    if (keyframe_last_candidate_) {
      step = odom_pose->GetPosition().Distance(keyframe_last_candidate_->GetPosition());
      keyframe_path_since_fix_ += step;
      keyframe_path_since_attempt_ += step;
    }
    keyframe_last_candidate_ = *odom_pose;
    if (keyframe_ridge_remaining_ > 0.0) {
      keyframe_ridge_remaining_ -= step;
      if (keyframe_ridge_max_nearby_ <= 0 ||
        keyframesNear(sensor_pose, keyframe_ridge_radius_, keyframe_ridge_max_nearby_) <
        static_cast<std::size_t>(keyframe_ridge_max_nearby_))
      {
        keyframe_add_reason_ = afw_interfaces::msg::ProfilingSlamScan::REASON_RIDGE_HOLD;
        return ScanAction::AddToGraph;
      }
    }
    if (keyframe_path_since_fix_ >= keyframe_fallback_distance_) {
      keyframe_add_reason_ = afw_interfaces::msg::ProfilingSlamScan::REASON_FALLBACK;
    }
    if (keyframe_path_since_fix_ < keyframe_fallback_distance_ && keyframeCovered(sensor_pose)) {
      if (keyframe_path_since_attempt_ < keyframe_correction_distance_) {
        return ScanAction::Skip;
      }
      keyframe_path_since_attempt_ = 0.0;
      return ScanAction::CorrectMoving;
    }
  }
  return ScanAction::AddToGraph;
}

/*****************************************************************************/
std::pair<double, double> SlamToolbox::positionStddevs(const Matrix3 & covariance)
/*****************************************************************************/
{
  const double a = covariance(0, 0), b = covariance(0, 1), c = covariance(1, 1);
  const double mean = 0.5 * (a + c);
  const double spread = std::sqrt(0.25 * (a - c) * (a - c) + b * b);
  return {std::sqrt(std::max(0.0, mean + spread)), std::sqrt(std::max(0.0, mean - spread))};
}

/*****************************************************************************/
bool SlamToolbox::isRidge(double major_stddev, double minor_stddev) const
/*****************************************************************************/
{
  return keyframe_ridge_stddev_ > 0.0 && major_stddev > keyframe_ridge_stddev_ &&
         (keyframe_ridge_ratio_ <= 0.0 || major_stddev > keyframe_ridge_ratio_ * minor_stddev);
}

/*****************************************************************************/
std::size_t SlamToolbox::keyframesNear(
  const Pose2 & sensor_pose, double radius, std::size_t limit)
/*****************************************************************************/
{
  Pose2 predicted;
  {
    boost::mutex::scoped_lock l(map_to_odom_mutex_);
    predicted = smapper_->toKartoPose(map_to_odom_ * smapper_->toTfPose(sensor_pose));
  }
  boost::mutex::scoped_lock lock(smapper_mutex_);
  const double max_squared = radius * radius;
  std::size_t count = 0;
  for (const LocalizedRangeScan * keyframe : smapper_->getMapper()->GetAllProcessedScans()) {
    if (keyframe == nullptr) {
      continue;
    }
    const Pose2 pose = keyframe->GetSensorPose();
    if (pose.GetPosition().SquaredDistance(predicted.GetPosition()) <= max_squared &&
      std::abs(karto::math::NormalizeAngle(pose.GetHeading() - predicted.GetHeading())) <=
      keyframe_heading_ && ++count >= limit)
    {
      break;
    }
  }
  return count;
}

/*****************************************************************************/
bool SlamToolbox::keyframeCovered(const Pose2 & sensor_pose)
/*****************************************************************************/
{
  // Where the scan is in the map frame, from the current map->odom.
  Pose2 predicted;
  {
    boost::mutex::scoped_lock l(map_to_odom_mutex_);
    predicted = smapper_->toKartoPose(map_to_odom_ * smapper_->toTfPose(sensor_pose));
  }
  boost::mutex::scoped_lock lock(smapper_mutex_);
  const double max_squared = keyframe_radius_ * keyframe_radius_;
  for (const LocalizedRangeScan * keyframe : smapper_->getMapper()->GetAllProcessedScans()) {
    if (keyframe == nullptr) {
      continue;
    }
    const Pose2 pose = keyframe->GetSensorPose();
    if (pose.GetPosition().SquaredDistance(predicted.GetPosition()) <= max_squared &&
      std::abs(karto::math::NormalizeAngle(pose.GetHeading() - predicted.GetHeading())) <=
      keyframe_heading_)
    {
      return true;
    }
  }
  return false;
}

/*****************************************************************************/
SlamToolbox::MovingAttempt SlamToolbox::correctMovingPose(
  LaserRangeFinder * laser, const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan,
  Pose2 & odom_pose)
/*****************************************************************************/
{
  MovingAttempt attempt;
  std::unique_ptr<LocalizedRangeScan> range_scan(getLocalizedRangeScan(laser, scan, odom_pose));
  const auto waiting = std::chrono::steady_clock::now();
  boost::mutex::scoped_lock lock(smapper_mutex_);
  const auto matching = std::chrono::steady_clock::now();
  afw_interfaces::msg::ProfilingSlamCorrection profile;
  profile.kind = afw_interfaces::msg::ProfilingSlamCorrection::KIND_MOVING;
  profile.lock_wait_ms = static_cast<float>(msSince(waiting));
  profile.path_since_fix_m = static_cast<float>(keyframe_path_since_fix_);
  const auto publish = [&](uint8_t outcome) {
      profile.header.stamp = wallStamp();
      profile.scan_stamp = scan->header.stamp;
      profile.outcome = outcome;
      profile.match_ms = static_cast<float>(msSince(matching));
      profile.response = static_cast<float>(attempt.response);
      profile.position_jump_m = static_cast<float>(
        attempt.matched.GetPosition().Distance(attempt.predicted.GetPosition()));
      profile.heading_jump_rad = static_cast<float>(std::abs(karto::math::NormalizeAngle(
        attempt.matched.GetHeading() - attempt.predicted.GetHeading())));
      profile.major_stddev_m = static_cast<float>(attempt.major_stddev);
      profile.minor_stddev_m = static_cast<float>(attempt.minor_stddev);
      slam_correction_pub_->publish(profile);
    };
  karto::Mapper * mapper = smapper_->getMapper();
  ++keyframe_corrections_;
  attempt.predicted = mapper->PredictCorrectedPose(range_scan.get());
  range_scan->SetCorrectedPose(attempt.predicted);

  // The reference: the nearest graph scans, as many as the running buffer holds, within its
  // distance.
  const Pose2 sensor = range_scan->GetSensorPose();
  const double max_squared = std::pow(mapper->getParamScanBufferMaximumScanDistance(), 2);
  std::vector<std::pair<double, LocalizedRangeScan *>> near;
  for (LocalizedRangeScan * keyframe : mapper->GetAllProcessedScans()) {
    if (keyframe == nullptr) {
      continue;
    }
    const double squared =
      keyframe->GetSensorPose().GetPosition().SquaredDistance(sensor.GetPosition());
    if (squared <= max_squared) {
      near.emplace_back(squared, keyframe);
    }
  }
  const std::size_t count =
    std::min(near.size(), static_cast<std::size_t>(mapper->getParamScanBufferSize()));
  std::partial_sort(near.begin(), near.begin() + count, near.end(),
    [](const auto & a, const auto & b) {return a.first < b.first;});
  LocalizedRangeScanVector reference;
  for (std::size_t i = 0; i < count; ++i) {
    reference.push_back(near[i].second);
  }

  Matrix3 covariance;
  covariance.SetToIdentity();
  attempt.response = mapper->MatchAgainst(range_scan.get(), reference, &covariance);
  attempt.matched = range_scan->GetCorrectedPose();
  std::tie(attempt.major_stddev, attempt.minor_stddev) = positionStddevs(covariance);
  // keyframe_ridge_max_nearby: past that many graph scans this close, a ridge is corrected.
  const auto ridge_full = [&]() {
      if (keyframe_ridge_max_nearby_ <= 0) {
        return false;
      }
      const double r2 = keyframe_ridge_radius_ * keyframe_ridge_radius_;
      int count = 0;
      for (const auto & [squared, keyframe] : near) {
        if (squared <= r2 && std::abs(karto::math::NormalizeAngle(
            keyframe->GetSensorPose().GetHeading() - sensor.GetHeading())) <= keyframe_heading_ &&
          ++count >= keyframe_ridge_max_nearby_)
        {
          return true;
        }
      }
      return false;
    };
  if (isRidge(attempt.major_stddev, attempt.minor_stddev) && !ridge_full()) {
    // Placing a keyframe here gives the graph the constraints a correction would not.
    attempt.ridge = true;
    keyframe_ridge_remaining_ = keyframe_ridge_hold_distance_;
    keyframe_add_reason_ = afw_interfaces::msg::ProfilingSlamScan::REASON_RIDGE;
    publish(afw_interfaces::msg::ProfilingSlamCorrection::OUTCOME_RIDGE);
    return attempt;
  }
  const bool response_ok = attempt.response >= keyframe_correction_min_response_;
  bool jump_ok = true;
  attempt.applied = attempt.matched;
  Eigen::Matrix3d applied_covariance = Eigen::Matrix3d::Zero();
  if (keyframe_correction_fusion_) {
    // Kalman update of the prediction by the match.
    Eigen::Matrix3d predicted_covariance = keyframe_fix_covariance_;
    predicted_covariance(0, 0) += std::pow(keyframe_fusion_stddev_xy_, 2) * keyframe_path_since_fix_;
    predicted_covariance(1, 1) += std::pow(keyframe_fusion_stddev_xy_, 2) * keyframe_path_since_fix_;
    predicted_covariance(2, 2) +=
      std::pow(keyframe_fusion_stddev_yaw_, 2) * keyframe_path_since_fix_;
    Eigen::Matrix3d match_covariance;
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        match_covariance(r, c) = covariance(r, c);
      }
    }
    if (keyframe_correction_ridge_axis_ratio_ > 0.0 &&
      attempt.major_stddev >= keyframe_correction_ridge_axis_ratio_ * attempt.minor_stddev)
    {
      // No information along the long axis: its variance as large as the prediction can't follow.
      const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> axes(
        match_covariance.topLeftCorner<2, 2>());
      const Eigen::Vector2d along = axes.eigenvectors().col(1);
      match_covariance.topLeftCorner<2, 2>() += 1e4 * along * along.transpose();
      attempt.ridge_axis = true;
    }
    const Eigen::Vector3d innovation(
      attempt.matched.GetX() - attempt.predicted.GetX(),
      attempt.matched.GetY() - attempt.predicted.GetY(),
      karto::math::NormalizeAngle(attempt.matched.GetHeading() - attempt.predicted.GetHeading()));
    const Eigen::Matrix3d innovation_covariance = predicted_covariance + match_covariance;
    const Eigen::Matrix3d gain = predicted_covariance * innovation_covariance.inverse();
    const Eigen::Vector3d update = gain * innovation;
    attempt.applied = Pose2(attempt.predicted.GetX() + update(0),
        attempt.predicted.GetY() + update(1),
        karto::math::NormalizeAngle(attempt.predicted.GetHeading() + update(2)));
    applied_covariance = (Eigen::Matrix3d::Identity() - gain) * predicted_covariance;
    if (keyframe_correction_gate_chi2_ > 0.0) {
      jump_ok = innovation.dot(innovation_covariance.inverse() * innovation) <=
        keyframe_correction_gate_chi2_;
    }
  }
  if (!keyframe_correction_fusion_ || keyframe_correction_gate_chi2_ <= 0.0) {
    jump_ok =
      attempt.applied.GetPosition().Distance(attempt.predicted.GetPosition()) <=
      keyframe_correction_max_translation_ &&
      std::abs(karto::math::NormalizeAngle(
        attempt.applied.GetHeading() - attempt.predicted.GetHeading())) <=
      keyframe_correction_max_heading_;
  }
  attempt.accepted = response_ok && jump_ok;
  if (!attempt.accepted) {
    publish(!response_ok ? afw_interfaces::msg::ProfilingSlamCorrection::OUTCOME_LOW_RESPONSE :
      afw_interfaces::msg::ProfilingSlamCorrection::OUTCOME_JUMP);
    return attempt;
  }
  ++keyframe_corrections_accepted_;
  keyframe_path_since_fix_ = 0.0;
  if (keyframe_correction_fusion_) {
    keyframe_fix_covariance_ = applied_covariance;
  }
  mapper->SetPredictionAnchor(range_scan->GetSensorName(), range_scan->GetOdometricPose(),
    attempt.applied, range_scan->GetTime());
  // The next keyframe is matched and linked against these, not the last scans added, which may
  // be far back by now.
  mapper->SetRunningScans(range_scan->GetSensorName(), reference);
  publish(afw_interfaces::msg::ProfilingSlamCorrection::OUTCOME_ACCEPTED);
  setTransformFromPoses(attempt.applied, odom_pose, scan->header.stamp, false);
  publishPose(attempt.applied, covariance, scan->header.stamp);
  return attempt;
}

/*****************************************************************************/
LocalizedRangeScan * SlamToolbox::addScan(
  LaserRangeFinder * laser,
  PosedScan & scan_w_pose)
/*****************************************************************************/
{
  return addScan(laser, scan_w_pose.scan, scan_w_pose.pose);
}

/*****************************************************************************/
LocalizedRangeScan * SlamToolbox::addScan(
  LaserRangeFinder * laser,
  const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan,
  Pose2 & odom_pose)
/*****************************************************************************/
{
  // get our localized range scan
  LocalizedRangeScan * range_scan = getLocalizedRangeScan(
    laser, scan, odom_pose);

  // Add the localized range scan to the smapper
  const auto waiting = std::chrono::steady_clock::now();
  boost::mutex::scoped_lock lock(smapper_mutex_);
  const double lock_wait_ms = msSince(waiting);
  // Karto's own time per phase, counted since the graph was made: the difference over this scan.
  const karto::MapperGraph * graph = smapper_->getMapper()->GetGraph();
  const auto phases_before =
    graph ? graph->GetPhaseSeconds() : karto::MapperGraph::PhaseSeconds{};
  const auto processing = std::chrono::steady_clock::now();
  // karto keeps a first scan's corrected pose (it predicts only from a previous scan).
  if (place_first_scan_by_map_to_odom_ && processor_type_ == PROCESS) {
    place_first_scan_by_map_to_odom_ = false;
    boost::mutex::scoped_lock l(map_to_odom_mutex_);
    range_scan->SetCorrectedPose(
      smapper_->toKartoPose(map_to_odom_ * smapper_->toTfPose(odom_pose)));
  }
  bool processed = false, update_reprocessing_transform = false;

  Matrix3 covariance;
  covariance.SetToIdentity();

  if (processor_type_ == PROCESS) {
    processed = smapper_->getMapper()->Process(range_scan, &covariance);
  } else if (processor_type_ == PROCESS_FIRST_NODE) {
    processed = smapper_->getMapper()->ProcessAtDock(range_scan, &covariance);
    processor_type_ = PROCESS;
    update_reprocessing_transform = true;
  } else if (processor_type_ == PROCESS_NEAR_REGION) {
    boost::mutex::scoped_lock l(pose_mutex_);
    if (!process_near_pose_) {
      RCLCPP_ERROR(get_logger(), "Process near region called without a "
        "valid region request. Ignoring scan.");
      return nullptr;
    }
    range_scan->SetOdometricPose(*process_near_pose_);
    range_scan->SetCorrectedPose(range_scan->GetOdometricPose());
    process_near_pose_.reset(nullptr);
    processed = smapper_->getMapper()->ProcessAgainstNodesNearBy(
      range_scan, false, &covariance);
    update_reprocessing_transform = true;
    processor_type_ = PROCESS;
  } else {
    RCLCPP_FATAL(get_logger(),
      "SlamToolbox: No valid processor type set! Exiting.");
    exit(-1);
  }

  // if successfully processed, create odom to map transformation
  // and add our scan to storage
  if (processed) {
    keyframe_path_since_fix_ = 0.0;
    // A keyframe's pose is as certain as its match.
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        keyframe_fix_covariance_(r, c) = covariance(r, c);
      }
    }
    // A scan added in a ridge hold that is a ridge itself keeps the hold going.
    const auto [major_stddev, minor_stddev] = positionStddevs(covariance);
    if (keyframe_ridge_remaining_ > 0.0 && isRidge(major_stddev, minor_stddev)) {
      keyframe_ridge_remaining_ = keyframe_ridge_hold_distance_;
    }
    afw_interfaces::msg::ProfilingSlamScan timing;
    timing.header.stamp = wallStamp();
    timing.scan_stamp = scan->header.stamp;
    timing.reason = keyframe_add_reason_;
    timing.lock_wait_ms = static_cast<float>(lock_wait_ms);
    timing.process_ms = static_cast<float>(msSince(processing));
    // The graph is made on the first scan; it then starts counting from zero.
    graph = smapper_->getMapper()->GetGraph();
    if (graph) {
      const auto & after = graph->GetPhaseSeconds();
      timing.near_ms = static_cast<float>((after.near - phases_before.near) * 1e3);
      timing.loop_ms = static_cast<float>((after.loop - phases_before.loop) * 1e3);
      timing.match_ms = static_cast<float>((after.match - phases_before.match) * 1e3);
      timing.solve_ms = static_cast<float>((after.solve - phases_before.solve) * 1e3);
      timing.near_chains =
        static_cast<uint32_t>(after.nearChains - phases_before.nearChains);
      timing.near_chains_matched =
        static_cast<uint32_t>(after.nearChainsMatched - phases_before.nearChainsMatched);
      std::tie(timing.graph_scans, timing.graph_edges) = graphSize(graph);
    }
    slam_scan_timing_pub_->publish(timing);

    if (enable_interactive_mode_) {
      scan_holder_->addScan(*scan);
    }

    setTransformFromPoses(range_scan->GetCorrectedPose(), odom_pose,
      scan->header.stamp, update_reprocessing_transform);
    dataset_->Add(range_scan);
    if (stationary_) {
      stationary_->onGraphScan(odom_pose, rclcpp::Time(scan->header.stamp).seconds());
    }

    publishPose(range_scan->GetCorrectedPose(), covariance, scan->header.stamp);
  } else {
    delete range_scan;
    range_scan = nullptr;
  }

  return range_scan;
}

/*****************************************************************************/
void SlamToolbox::undoScanAcceptance()
/*****************************************************************************/
{
  last_scan_pose_ = previous_scan_pose_;
  last_scan_time_ = previous_scan_time_;
}

/*****************************************************************************/
SlamToolbox::StationaryAttempt SlamToolbox::correctStationaryPose(
  LaserRangeFinder * laser, const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan,
  Pose2 & odom_pose)
/*****************************************************************************/
{
  StationaryAttempt attempt;
  std::unique_ptr<LocalizedRangeScan> range_scan(getLocalizedRangeScan(laser, scan, odom_pose));
  const auto waiting = std::chrono::steady_clock::now();
  boost::mutex::scoped_lock lock(smapper_mutex_);
  const auto matching = std::chrono::steady_clock::now();
  const double lock_wait_ms = msSince(waiting);
  karto::Mapper * mapper = smapper_->getMapper();
  attempt.predicted = mapper->PredictCorrectedPose(range_scan.get());
  Matrix3 covariance;
  covariance.SetToIdentity();
  attempt.response = mapper->MatchOnly(range_scan.get(), &covariance);
  attempt.matched = range_scan->GetCorrectedPose();
  attempt.verdict = stationary_->evaluate(attempt.predicted, attempt.matched, attempt.response,
      odom_pose, rclcpp::Time(scan->header.stamp).seconds());
  {
    using Correction = afw_interfaces::msg::ProfilingSlamCorrection;
    Correction profile;
    profile.header.stamp = wallStamp();
    profile.scan_stamp = scan->header.stamp;
    profile.kind = Correction::KIND_STATIONARY;
    const auto reason = attempt.verdict.reason;
    profile.outcome = attempt.verdict.accepted ? Correction::OUTCOME_ACCEPTED :
      reason == StationaryCorrection::Reason::LowResponse ? Correction::OUTCOME_LOW_RESPONSE :
      reason == StationaryCorrection::Reason::Heading ||
      reason == StationaryCorrection::Reason::Translation ? Correction::OUTCOME_JUMP :
      Correction::OUTCOME_REJECTED;
    profile.reason = StationaryCorrection::toString(reason);
    profile.lock_wait_ms = static_cast<float>(lock_wait_ms);
    profile.match_ms = static_cast<float>(msSince(matching));
    profile.response = static_cast<float>(attempt.response);
    profile.position_jump_m = static_cast<float>(
      attempt.matched.GetPosition().Distance(attempt.predicted.GetPosition()));
    profile.heading_jump_rad = static_cast<float>(std::abs(karto::math::NormalizeAngle(
      attempt.matched.GetHeading() - attempt.predicted.GetHeading())));
    const auto [major_stddev, minor_stddev] = positionStddevs(covariance);
    profile.major_stddev_m = static_cast<float>(major_stddev);
    profile.minor_stddev_m = static_cast<float>(minor_stddev);
    slam_correction_pub_->publish(profile);
  }
  const double heading_deg = karto::math::NormalizeAngle(
    attempt.matched.GetHeading() - attempt.predicted.GetHeading()) * 180.0 / M_PI;
  if (!attempt.verdict.accepted) {
    // A rejected match (implausible as drift) is worth seeing; waiting for agreement is not.
    const auto reason = attempt.verdict.reason;
    const bool rejected = reason == StationaryCorrection::Reason::LowResponse ||
      reason == StationaryCorrection::Reason::Heading ||
      reason == StationaryCorrection::Reason::Translation;
    const char * format = "Stationary correction not applied (%s): heading %.2f deg "
      "(limit %.2f), response %.3f";
    if (rejected) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 60000, format,
        StationaryCorrection::toString(reason), heading_deg,
        attempt.verdict.heading_limit * 180.0 / M_PI, attempt.response);
    } else {
      RCLCPP_DEBUG(get_logger(), format, StationaryCorrection::toString(reason), heading_deg,
        attempt.verdict.heading_limit * 180.0 / M_PI, attempt.response);
    }
    return attempt;
  }
  const Pose2 corrected =
    StationaryCorrection::applied(attempt.predicted, attempt.matched, attempt.verdict);
  mapper->SetPredictionAnchor(range_scan->GetSensorName(), range_scan->GetOdometricPose(),
    corrected, range_scan->GetTime());
  setTransformFromPoses(corrected, odom_pose, scan->header.stamp, false);
  publishPose(corrected, covariance, scan->header.stamp);
  RCLCPP_DEBUG(get_logger(), "Stationary correction: heading %.2f deg, position %s, response %.3f",
    heading_deg, attempt.verdict.position ? "corrected" : "kept", attempt.response);
  return attempt;
}

/*****************************************************************************/
void SlamToolbox::publishPose(
  const Pose2 & pose,
  const Matrix3 & cov,
  const rclcpp::Time & t)
/*****************************************************************************/
{
  geometry_msgs::msg::PoseWithCovarianceStamped pose_msg;
  pose_msg.header.stamp = t;
  pose_msg.header.frame_id = map_frame_;

  tf2::Quaternion q(0., 0., 0., 1.0);
  q.setRPY(0., 0., pose.GetHeading());
  tf2::Transform transform(q, tf2::Vector3(pose.GetX(), pose.GetY(), 0.0));
  tf2::toMsg(transform, pose_msg.pose.pose);

  pose_msg.pose.covariance[0] = cov(0, 0) * position_covariance_scale_;  // x
  pose_msg.pose.covariance[1] = cov(0, 1) * position_covariance_scale_;  // xy
  pose_msg.pose.covariance[6] = cov(1, 0) * position_covariance_scale_;  // xy
  pose_msg.pose.covariance[7] = cov(1, 1) * position_covariance_scale_;  // y
  pose_msg.pose.covariance[35] = cov(2, 2) * yaw_covariance_scale_;      // yaw

  pose_pub_->publish(pose_msg);
}

/*****************************************************************************/
bool SlamToolbox::mapCallback(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<nav_msgs::srv::GetMap::Request> req,
  std::shared_ptr<nav_msgs::srv::GetMap::Response> res)
/*****************************************************************************/
{
  if (map_.map.info.width && map_.map.info.height) {
    boost::mutex::scoped_lock lock(smapper_mutex_);
    *res = map_;
    return true;
  } else {
    return false;
  }
}

/*****************************************************************************/
bool SlamToolbox::pauseNewMeasurementsCallback(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<slam_toolbox::srv::Pause::Request> req,
  std::shared_ptr<slam_toolbox::srv::Pause::Response> resp)
/*****************************************************************************/
{
  bool curr_state = isPaused(NEW_MEASUREMENTS);
  state_.set(NEW_MEASUREMENTS, !curr_state);

  this->set_parameter({"paused_new_measurements", !curr_state});
  RCLCPP_INFO(get_logger(), "SlamToolbox: Toggled to %s",
    !curr_state ? "pause taking new measurements." :
    "actively taking new measurements.");
  resp->status = true;
  return true;
}

/*****************************************************************************/
bool SlamToolbox::isPaused(const PausedApplication & app)
/*****************************************************************************/
{
  return state_.get(app);
}

/*****************************************************************************/
bool SlamToolbox::serializePoseGraphCallback(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<slam_toolbox::srv::SerializePoseGraph::Request> req,
  std::shared_ptr<slam_toolbox::srv::SerializePoseGraph::Response> resp)
/*****************************************************************************/
{
  std::string filename = req->filename;

  // if we're inside the snap, we need to write to commonly accessible space
  if (snap_utils::isInSnap()) {
    filename = snap_utils::getSnapPath() + std::string("/") + filename;
  }

  boost::mutex::scoped_lock lock(smapper_mutex_);
  if (serialization::write(filename, *smapper_->getMapper(), *dataset_, shared_from_this())) {
    resp->result = resp->RESULT_SUCCESS;
  } else {
    resp->result = resp->RESULT_FAILED_TO_WRITE_FILE;
  }

  return true;
}

/*****************************************************************************/
void SlamToolbox::loadSerializedPoseGraph(
  std::unique_ptr<Mapper> & mapper,
  std::unique_ptr<Dataset> & dataset)
/*****************************************************************************/
{
  boost::mutex::scoped_lock lock(smapper_mutex_);

  solver_->Reset();

  if (dataset->GetLasers().size() < 1) {
    RCLCPP_FATAL(get_logger(), "loadSerializedPoseGraph: Cannot deserialize "
      "dataset with no laser objects.");
    exit(-1);
  }

  // Register the deserialized laser sensor with the SensorManager singleton *before* replaying
  // nodes/constraints below: if extrinsic calibration is enabled, AddConstraint looks up each
  // edge's sensor by name (to seed/anchor the live extrinsic parameter block), and that lookup
  // throws if the sensor isn't registered yet. The prior is anchored to whatever offset was
  // last saved with this map (not re-queried from TF), so it starts from the best available
  // estimate rather than the original CAD/mounting nominal -- see loadSerializedPoseGraph's
  // header comment in PLAN.md step 8 for why this is an accepted, documented trade-off.
  LaserRangeFinder * laser =
    dynamic_cast<LaserRangeFinder *>(
    dataset->GetLasers()[0]);
  Sensor * pSensor = dynamic_cast<Sensor *>(laser);
  if (pSensor) {
    SensorManager::GetInstance()->RegisterSensor(pSensor);
    lasers_.clear();
  } else {
    RCLCPP_ERROR(get_logger(), "Invalid sensor pointer in dataset."
      " Unable to register sensor.");
  }

  // add the nodes and constraints to the optimizer
  VerticeMap mapper_vertices = mapper->GetGraph()->GetVertices();
  VerticeMap::iterator vertex_map_it = mapper_vertices.begin();
  for (vertex_map_it; vertex_map_it != mapper_vertices.end(); ++vertex_map_it) {
    ScanMap::iterator vertex_it = vertex_map_it->second.begin();
    for (vertex_it; vertex_it != vertex_map_it->second.end(); ++vertex_it) {
      if (vertex_it->second != nullptr) {
        solver_->AddNode(vertex_it->second);
      }
    }
  }

  EdgeVector mapper_edges = mapper->GetGraph()->GetEdges();
  EdgeVector::iterator edges_it = mapper_edges.begin();
  for (edges_it; edges_it != mapper_edges.end(); ++edges_it) {
    if (*edges_it != nullptr) {
      solver_->AddConstraint(*edges_it);
    }
  }

  mapper->SetScanSolver(solver_.get());

  // move the memory to our working dataset
  smapper_->setMapper(mapper.release());
  smapper_->configure(shared_from_this());
  dataset_.reset(dataset.release());

  closure_assistant_->setMapper(smapper_->getMapper());

  if (!smapper_->getMapper()) {
    RCLCPP_FATAL(get_logger(),
      "loadSerializedPoseGraph: Could not properly load "
      "a valid mapping object. Did you modify something by hand?");
    exit(-1);
  }

  solver_->Compute();
}

/*****************************************************************************/
void SlamToolbox::resetMap()
/*****************************************************************************/
{
  boost::mutex::scoped_lock lock(smapper_mutex_);
  RCLCPP_INFO(get_logger(), "Resetting the map: a new map starts from the next scan");

  // Resetting the solver drops the extrinsic estimate; give it back as the seed it restarts from
  // (corrections are relative to the nominal mount).
  std::vector<std::pair<std::string, Pose2>> extrinsics;
  for (const auto & [name, estimate] : solver_->GetSensorOffsetCorrections()) {
    const Pose2 & nominal = solver_->GetSensorNominalOffsets().at(name);
    extrinsics.emplace_back(name, karto::Transform(nominal).InverseTransformPose(estimate));
    RCLCPP_INFO(get_logger(), "Keeping the %s extrinsic: yaw %.3f deg off the nominal mount",
      name.c_str(), extrinsics.back().second.GetHeading() * 180.0 / M_PI);
  }

  // A new mapper (as when loading a pose graph) clears everything the old graph left behind.
  smapper_->setMapper(new Mapper());
  smapper_->configure(shared_from_this());
  smapper_->getMapper()->SetScanSolver(solver_.get());
  closure_assistant_->setMapper(smapper_->getMapper());
  solver_->Reset();

  // The dataset owns the scans; the lasers stay.
  std::vector<LocalizedRangeScan *> scans;
  for (const auto & [id, data] : dataset_->GetData()) {
    if (auto * scan = dynamic_cast<LocalizedRangeScan *>(data)) {
      scans.push_back(scan);
    }
  }
  for (LocalizedRangeScan * scan : scans) {
    dataset_->RemoveData(scan);
  }

  for (const auto & [name, correction] : extrinsics) {
    solver_->SetSensorOffsetCorrection(correction);
    for (auto & [frame, metadata] : lasers_) {
      LaserRangeFinder * laser = metadata.getLaser();
      Pose2 estimate;
      if (laser->GetName().ToString() == name &&
        solver_->InitializeSensorOffset(name, solver_->GetSensorNominalOffsets().at(name),
        estimate))
      {
        laser->SetOffsetPose(estimate);
      }
    }
  }
  closure_assistant_->updateExtrinsicCalibration();

  processor_type_ = PROCESS;
  place_first_scan_by_map_to_odom_ = true;
  first_measurement_ = true;
  if (stationary_) {
    stationary_->reset();
  }

  // The map and graph are next published from the new graph only after map_update_interval;
  // until then show them cleared (the map all unknown, same extent, so the map display keeps its
  // framing).
  if (!map_.map.data.empty()) {
    std::fill(map_.map.data.begin(), map_.map.data.end(), -1);
    map_.map.header.stamp = now();
    sst_->publish(std::make_unique<nav_msgs::msg::OccupancyGrid>(map_.map));
  }
  closure_assistant_->publishGraph();
}

/*****************************************************************************/
bool SlamToolbox::deserializePoseGraphCallback(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<slam_toolbox::srv::DeserializePoseGraph::Request> req,
  std::shared_ptr<slam_toolbox::srv::DeserializePoseGraph::Response> resp)
/*****************************************************************************/
{
  if (req->match_type == slam_toolbox::srv::DeserializePoseGraph::Request::UNSET) {
    RCLCPP_ERROR(get_logger(), "Deserialization called without valid"
      " processor type set. Undefined behavior!");
    return false;
  }

  std::string filename = req->filename;

  if (filename.empty()) {
    RCLCPP_WARN(get_logger(), "No map file given!");
    return true;
  }

  // if we're inside the snap, we need to write to commonly accessible space
  if (snap_utils::isInSnap()) {
    filename = snap_utils::getSnapPath() + std::string("/") + filename;
  }

  std::unique_ptr<Dataset> dataset = std::make_unique<Dataset>();
  std::unique_ptr<Mapper> mapper = std::make_unique<Mapper>();

  if (!serialization::read(filename, *mapper, *dataset, shared_from_this())) {
    RCLCPP_ERROR(get_logger(), "DeserializePoseGraph: Failed to read "
      "file: %s.", filename.c_str());
    return true;
  }
  RCLCPP_DEBUG(get_logger(), "DeserializePoseGraph: Successfully read file.");

  loadSerializedPoseGraph(mapper, dataset);
  updateMap();

  first_measurement_ = true;
  if (stationary_) {
    stationary_->reset();
  }
  boost::mutex::scoped_lock l(pose_mutex_);
  switch (req->match_type) {
    case procType::START_AT_FIRST_NODE:
      processor_type_ = PROCESS_FIRST_NODE;
      break;
    case procType::START_AT_GIVEN_POSE:
      processor_type_ = PROCESS_NEAR_REGION;
      process_near_pose_ = std::make_unique<Pose2>(req->initial_pose.x,
          req->initial_pose.y, req->initial_pose.theta);
      break;
    case procType::LOCALIZE_AT_POSE:
      processor_type_ = PROCESS_LOCALIZATION;
      process_near_pose_ = std::make_unique<Pose2>(req->initial_pose.x,
          req->initial_pose.y, req->initial_pose.theta);
      break;
    default:
      RCLCPP_FATAL(get_logger(),
        "Deserialization called without valid processor type set.");
  }

  return true;
}

}  // namespace slam_toolbox
