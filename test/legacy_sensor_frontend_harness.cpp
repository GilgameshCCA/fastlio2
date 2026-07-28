/**
 * Public forwarding implementation for legacy frontend characterization.
 *
 * Usage is defined by legacy_sensor_frontend_harness.hpp. This module owns no
 * old globals and names no ROS, PCL, ImuProcess, IKFoM, or MeasureGroup type;
 * every operation delegates to one opaque private bridge instance.
 *
 * Production code must not link this test wrapper or bypass it to include the
 * private bridge.
 */
#include "legacy_sensor_frontend_harness.hpp"

#include "legacy_sensor_frontend_legacy_bridge.hpp"

namespace fast_lio {
namespace test {

struct LegacySensorFrontendHarness::Impl {
  // Owns the unique opaque bridge used by this public wrapper.
  internal::LegacyFrontendBridge bridge;
};

LegacySensorFrontendHarness::LegacySensorFrontendHarness()
    : impl_(new Impl()) {}

LegacySensorFrontendHarness::~LegacySensorFrontendHarness() = default;

void LegacySensorFrontendHarness::reset() {
  impl_->bridge.reset();
}

void LegacySensorFrontendHarness::setTimeConfiguration(
    bool self_sync,
    double fixed_offset_seconds) {
  impl_->bridge.setTimeConfiguration(
      self_sync, fixed_offset_seconds);
}

void LegacySensorFrontendHarness::setPreprocessConfiguration(
    const LegacyPreprocessConfiguration& configuration) {
  impl_->bridge.setPreprocessConfiguration(configuration);
}

void LegacySensorFrontendHarness::setScanStatistics(
    double mean_seconds,
    int sample_count) {
  impl_->bridge.setScanStatistics(mean_seconds, sample_count);
}

double LegacySensorFrontendHarness::pushImu(
    double raw_time_seconds) {
  return impl_->bridge.pushImu(raw_time_seconds);
}

double LegacySensorFrontendHarness::pushImu(
    const LegacyRawImuSample& sample) {
  return impl_->bridge.pushImu(sample);
}

void LegacySensorFrontendHarness::pushEmptyLidar(
    double raw_time_seconds) {
  impl_->bridge.pushEmptyLidar(raw_time_seconds);
}

void LegacySensorFrontendHarness::pushLidar(
    double raw_time_seconds,
    const std::vector<LegacyRawMid360Point>& points) {
  impl_->bridge.pushLidar(raw_time_seconds, points);
}

void LegacySensorFrontendHarness::overrideNewestLidarCloud(
    const LegacyPointCloudOverride& override_values) {
  impl_->bridge.overrideNewestLidarCloud(override_values);
}

void LegacySensorFrontendHarness::queueProcessedLidar(
    double begin_time_seconds,
    const std::vector<float>& offsets_ms) {
  impl_->bridge.queueProcessedLidar(
      begin_time_seconds, offsets_ms);
}

LegacyMeasurementObservation
LegacySensorFrontendHarness::trySync() {
  return impl_->bridge.trySync();
}

LegacyFrontendState LegacySensorFrontendHarness::state() const {
  return impl_->bridge.state();
}

LegacySortObservation LegacySensorFrontendHarness::sortByOffset(
    const std::vector<std::pair<float, int>>& points) const {
  return impl_->bridge.sortByOffset(points);
}

}  // namespace test
}  // namespace fast_lio
