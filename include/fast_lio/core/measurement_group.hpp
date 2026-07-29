#ifndef FAST_LIO_CORE_MEASUREMENT_GROUP_HPP
#define FAST_LIO_CORE_MEASUREMENT_GROUP_HPP

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <cstdint>
#include <memory>
#include <vector>

#include "fast_lio/core/sensor_data.hpp"

namespace fast_lio {
namespace core {

/**
 * One IMU value paired with its frontend-corrected grouping time.
 *
 * sample retains the raw source timestamp used for rollback and continuity
 * checks. corrected_timestamp_seconds is in the LiDAR grouping clock and is
 * the only timestamp used to select a measurement group.
 */
struct GroupedImuSample {
  // Original value and raw source-clock timestamp accepted by the frontend.
  ImuSample sample;
  // Frontend-corrected timestamp in LiDAR-clock seconds.
  double corrected_timestamp_seconds;
};

/**
 * Exclusive, ROS-independent input transferred from the sensor frontend to
 * the IMU processor.
 *
 * Contract:
 * - epoch_id identifies the frontend epoch that produced the group.
 * - LiDAR begin/end times are seconds in the LiDAR source clock and begin is
 *   not later than end for a ready group.
 * - lidar coordinates remain metres in the LiDAR sensor frame; point
 *   curvature remains the offset from the frame start in milliseconds.
 * - Each grouped IMU value retains its raw timestamp and separately carries
 *   its corrected timestamp in the LiDAR grouping clock. Acceleration and
 *   angular velocity retain the units and IMU-frame axes documented by
 *   ImuSample.
 * - A group returned as ready owns a non-null cloud and all IMU values. The
 *   unique pointer makes the group move-only; no storage aliases frontend
 *   queues. A manually constructed null cloud remains expressible so the
 *   internal processor can reject it as a fault.
 *
 * Example:
 *   MeasurementGroup group{
 *       epoch, begin, end,
 *       std::make_unique<pcl::PointCloud<pcl::PointXYZINormal>>(),
 *       {corrected_imu}};
 *
 * This is a transfer object, not a queue or processor facade. Callers must
 * not replace exclusive ownership with shared ownership, expose frontend
 * storage through it, or add ROS, Livox, or IKFoM types to this module.
 */
struct MeasurementGroup {
  // Canonical point type transferred from the frontend to IMU processing.
  using Point = pcl::PointXYZINormal;
  // Exclusively owned PCL cloud type at the frontend/processor boundary.
  using PointCloud = pcl::PointCloud<Point>;

  // Frontend epoch in which every item in this group was accepted.
  std::uint64_t epoch_id;
  // LiDAR frame start in source-clock seconds.
  double lidar_begin_time_seconds;
  // LiDAR frame end in source-clock seconds.
  double lidar_end_time_seconds;
  // Exclusively owned preprocessed cloud; non-null for frontend-ready groups.
  std::unique_ptr<PointCloud> lidar;
  // Time-ordered IMU values with separate raw and corrected timestamps.
  std::vector<GroupedImuSample> imu_samples;
};

}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_MEASUREMENT_GROUP_HPP
