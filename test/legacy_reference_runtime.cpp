/**
 * Public forwarding implementation for legacy reference generation.
 *
 * Usage is defined by legacy_reference_runtime.hpp. This module owns no old
 * globals and names no ROS, PCL, ImuProcess, IKFoM, or MeasureGroup type; each
 * operation delegates to one opaque private runtime bridge.
 *
 * Production code must not link this wrapper or include the private bridge.
 */
#include "legacy_reference_runtime.hpp"

#include "legacy_sensor_frontend_legacy_bridge.hpp"

namespace fast_lio {
namespace test {

struct LegacyReferenceRuntime::Impl {
  // Constructs the unique opaque runtime used by this public wrapper.
  explicit Impl(const LegacyReferenceConfiguration& configuration)
      : bridge(configuration) {}

  internal::LegacyRuntimeBridge bridge;
};

LegacyReferenceRuntime::LegacyReferenceRuntime(
    const LegacyReferenceConfiguration& configuration)
    : impl_(new Impl(configuration)) {}

LegacyReferenceRuntime::~LegacyReferenceRuntime() = default;

double LegacyReferenceRuntime::pushImu(
    const LegacyRawImuSample& sample) {
  return impl_->bridge.pushImu(sample);
}

void LegacyReferenceRuntime::pushLidar(
    double timestamp_seconds,
    const std::vector<LegacyRawMid360Point>& points) {
  impl_->bridge.pushLidar(timestamp_seconds, points);
}

void LegacyReferenceRuntime::overrideNewestLidarCloud(
    const LegacyPointCloudOverride& override_values) {
  impl_->bridge.overrideNewestLidarCloud(override_values);
}

LegacyReferenceActionObservation LegacyReferenceRuntime::poll(
    LegacyCoordinatorAction expected_action,
    bool expected_output_written) {
  return impl_->bridge.poll(
      expected_action, expected_output_written);
}

LegacyFilterObservation LegacyReferenceRuntime::filterState() const {
  return impl_->bridge.filterState();
}

LegacyFrontendState LegacyReferenceRuntime::frontendState() const {
  return impl_->bridge.frontendState();
}

LegacyCoordinatorObservation
LegacyReferenceRuntime::coordinatorState() const {
  return impl_->bridge.coordinatorState();
}

}  // namespace test
}  // namespace fast_lio
