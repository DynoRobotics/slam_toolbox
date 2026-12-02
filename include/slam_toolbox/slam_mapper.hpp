/*
 * Author
 * Copyright (c) 2019 Samsung Research America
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

#ifndef SLAM_TOOLBOX__SLAM_MAPPER_HPP_
#define SLAM_TOOLBOX__SLAM_MAPPER_HPP_

#include <cstdint>
#include <memory>
#include <unordered_map>
#include <vector>
#include "geometry_msgs/msg/quaternion.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.h"
#include "slam_toolbox/toolbox_types.hpp"

namespace mapper_utils
{

using namespace ::karto;  // NOLINT

class SMapper
{
public:
  SMapper();
  ~SMapper();

  // get occupancy grid from scans
  karto::OccupancyGrid * getOccupancyGrid(const double & resolution);

  // What an occupancy grid is built from, copied out of the mapper so that the grid can be
  // built without holding it (SlamToolbox::updateMap): building traces every reading of every
  // scan, seconds on a large map, and scans would wait for it meanwhile.
  struct MapScan
  {
    karto::Pose2 sensor_pose;
    // The scan's range readings, which never change; copied once per scan and shared by every
    // snapshot after.
    std::shared_ptr<const std::vector<float>> ranges;
    double minimum_angle;
    double angular_resolution;
    double minimum_range;
    double maximum_range;
    double range_threshold;
  };
  struct MapSnapshot
  {
    std::vector<MapScan> scans;
    kt_int32u min_pass_through = 0;
    double occupancy_threshold = 0.0;
    // generation() when taken: a snapshot from before a reset is of a map that is gone.
    std::uint64_t generation = 0;
  };

  // Copies the scans' poses (and the readings of scans not seen before). Caller holds the
  // mutex guarding the mapper; takes milliseconds. Reads nothing a dirty scan would recompute
  // (points, bounding box), so it never recomputes scans under the lock.
  MapSnapshot snapshotMap();
  // Builds the grid getOccupancyGrid would have, from a snapshot alone: no lock needed.
  // nullptr without scans.
  static karto::OccupancyGrid * buildOccupancyGrid(
    const MapSnapshot & snapshot, double resolution);
  // Changes when the scans are replaced (setMapper, Reset). Caller holds the mapper's mutex.
  std::uint64_t generation() const {return generation_;}

  // convert Karto pose to TF pose
  tf2::Transform toTfPose(const karto::Pose2 & pose) const;

  // convert TF pose to karto pose
  karto::Pose2 toKartoPose(const tf2::Transform & pose) const;

  void configure(const rclcpp::Node::SharedPtr & node);
  void Reset();

  // // processors
  // kt_bool ProcessAtDock(LocalizedRangeScan* pScan);
  // kt_bool ProcessAgainstNode(LocalizedRangeScan* pScan,  const int& nodeId);
  // kt_bool ProcessAgainstNodesNearBy(LocalizedRangeScan* pScan);
  // kt_bool ProcessLocalization(LocalizedRangeScan* pScan);

  void setMapper(karto::Mapper * mapper);
  karto::Mapper * getMapper();

  void clearLocalizationBuffer();

protected:
  std::unique_ptr<karto::Mapper> mapper_;
  // snapshotMap's copies of the scans' readings, by unique id; cleared with the scans.
  std::unordered_map<kt_int32s, std::shared_ptr<const std::vector<float>>> map_ranges_;
  std::uint64_t generation_ = 0;
};

}  // namespace mapper_utils

#endif   // SLAM_TOOLBOX__SLAM_MAPPER_HPP_
