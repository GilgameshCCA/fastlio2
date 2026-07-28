#ifndef FAST_LIO_TEST_LEGACY_REFERENCE_PROTOCOL_HPP
#define FAST_LIO_TEST_LEGACY_REFERENCE_PROTOCOL_HPP

#include "legacy_reference_fixture_types.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <variant>
#include <vector>

/**
 * Strict test-only protocol model and parser for legacy reference generation.
 *
 * Public interface: parseLegacyReferenceProtocol() reads exactly one
 * legacy_equivalence case and returns its complete configuration and ordered
 * callback/poll events.
 *
 * Usage example:
 *   const LegacyReferenceProtocolCase fixture =
 *       parseLegacyReferenceProtocol(protocol_path);
 *
 * Boundaries: parsing performs no ROS callback, legacy processing, file
 * generation, or production state mutation. Production code must not include
 * this header or depend on this generation protocol.
 */
namespace fast_lio {
namespace test {

constexpr const char* kLegacyReferenceProtocolSchema =
    "fast_lio_legacy_reference_v1";

// One IMU callback event and its stable source identity.
struct LegacyReferenceImuEvent {
  std::uint64_t event_index = 0;
  std::string sample_id;
  LegacyRawImuSample sample;
};

// One LiDAR callback event with raw points and expected preprocessing order.
struct LegacyReferenceLidarEvent {
  std::uint64_t event_index = 0;
  std::string frame_id;
  double timestamp_seconds = 0.0;
  std::vector<LegacyRawMid360Point> points;
  std::vector<std::size_t> expected_preprocessed_point_indices;
  std::optional<LegacyPointCloudOverride> cloud_override;
};

// One explicit legacy sync/coordinator polling event.
struct LegacyReferenceSyncEvent {
  std::uint64_t event_index = 0;
  LegacyCoordinatorAction expected_action =
      LegacyCoordinatorAction::kNotReady;
  bool expected_output_written = false;
};

using LegacyReferenceProtocolEvent = std::variant<
    LegacyReferenceImuEvent,
    LegacyReferenceLidarEvent,
    LegacyReferenceSyncEvent>;

// One fully parsed single-case generator input.
struct LegacyReferenceProtocolCase {
  std::string case_id;
  LegacyReferenceConfiguration configuration;
  std::vector<LegacyReferenceProtocolEvent> events;
};

// Reads and validates one strict UTF-8/LF/tab legacy reference protocol.
LegacyReferenceProtocolCase parseLegacyReferenceProtocol(
    const std::string& path);

}  // namespace test
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_LEGACY_REFERENCE_PROTOCOL_HPP
