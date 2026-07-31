#include "sensor_frontend_test_access.hpp"

#include "sensor_frontend_impl.hpp"

namespace fast_lio {
namespace core {

// Copies the task-scoped internal values required by frontend unit tests.
SensorFrontendTestSnapshot SensorFrontendTestAccess::snapshot(
    const SensorFrontend& frontend) {
  const SensorFrontend::Impl& impl = *frontend.impl_;
  std::size_t queued_source_points = 0;
  for (const Mid360Frame& frame : impl.lidar_queue_) {
    queued_source_points += frame.points.size();
  }

  SensorFrontendTestSnapshot snapshot{};
  snapshot.queued_lidar_frames = impl.lidar_queue_.size();
  snapshot.queued_lidar_source_points =
      queued_source_points;
  snapshot.queued_imu_samples = impl.imu_queue_.size();
  snapshot.has_pending_lidar =
      impl.pending_lidar_.has_value();
  snapshot.has_in_flight_lidar =
      impl.in_flight_lidar_.has_value();
  snapshot.preprocessing_calls =
      impl.preprocessing_calls_;
  snapshot.last_raw_lidar_time_seconds =
      impl.last_raw_lidar_time_seconds_;
  snapshot.last_raw_imu_time_seconds =
      impl.last_raw_imu_time_seconds_;
  snapshot.latest_corrected_imu_time_seconds =
      impl.latest_corrected_imu_time_seconds_;
  snapshot.auto_offset_seconds =
      impl.auto_offset_seconds_;

  if (!impl.lidar_queue_.empty()) {
    snapshot.newest_lidar_raw_time_seconds =
        impl.lidar_queue_.back().timestamp_seconds;
  }
  if (!impl.imu_queue_.empty()) {
    snapshot.oldest_imu = impl.imu_queue_.front();
    snapshot.newest_imu = impl.imu_queue_.back();
  }
  if (impl.pending_lidar_.has_value()) {
    snapshot.pending_source_points =
        impl.pending_lidar_->source_point_count;
    snapshot.pending_output_points =
        impl.pending_lidar_->cloud->size();
  }
  if (impl.in_flight_lidar_.has_value()) {
    snapshot.in_flight_source_points =
        impl.in_flight_lidar_->source_point_count;
  }
  return snapshot;
}

// Copies logical sizes, lifetime maxima, and reusable scratch capacities.
SensorFrontendStorageSnapshot
SensorFrontendTestAccess::storageSnapshot(
    const SensorFrontend& frontend) {
  const SensorFrontend::Impl& impl = *frontend.impl_;
  SensorFrontendStorageSnapshot snapshot{};
  snapshot.lidar_frames_including_pending =
      impl.lidarFrameCount();
  snapshot.lidar_source_points_including_pending =
      impl.lidarSourcePointCount();
  snapshot.imu_samples = impl.imu_queue_.size();
  snapshot.pending_lidar_frames =
      impl.pending_lidar_.has_value() ? 1U : 0U;
  snapshot.lidar_frames_high_water_mark =
      impl.lidar_frames_high_water_mark_;
  snapshot.lidar_source_points_high_water_mark =
      impl.lidar_source_points_high_water_mark_;
  snapshot.imu_samples_high_water_mark =
      impl.imu_samples_high_water_mark_;
  snapshot.pending_lidar_frames_high_water_mark =
      impl.pending_lidar_frames_high_water_mark_;
  snapshot.pending_source_points_high_water_mark =
      impl.pending_source_points_high_water_mark_;
  snapshot.pending_output_points_high_water_mark =
      impl.pending_output_points_high_water_mark_;
  if (impl.pending_lidar_.has_value()) {
    snapshot.pending_source_points =
        impl.pending_lidar_->source_point_count;
    snapshot.pending_output_points =
        impl.pending_lidar_->cloud->size();
  }
  snapshot.preprocessing =
      Mid360PreprocessorTestAccess::snapshot(
          impl.preprocessor_);
  return snapshot;
}

}  // namespace core
}  // namespace fast_lio
