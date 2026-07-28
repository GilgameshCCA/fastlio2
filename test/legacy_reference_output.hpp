#ifndef FAST_LIO_TEST_LEGACY_REFERENCE_OUTPUT_HPP
#define FAST_LIO_TEST_LEGACY_REFERENCE_OUTPUT_HPP

#include "legacy_reference_protocol.hpp"

#include <cstddef>
#include <string>
#include <vector>

/**
 * Test-only result model and seven-file CSV output boundary.
 *
 * Public interface: the runner stores validated startup/action snapshots in a
 * LegacyReferenceRunResult and calls writeLegacyReferenceOutputs() once.
 * Event/group/frontend epoch columns serialize the protocol-owned test
 * coordinator value; they do not assert an old production epoch field.
 *
 * Usage example:
 *   LegacyReferenceRunResult result;
 *   writeLegacyReferenceOutputs(output_directory, case_id, result);
 *
 * Boundaries: this module serializes immutable observations only. It must not
 * parse protocols, invoke callbacks, run the processor, or expose an API to
 * production code.
 */
namespace fast_lio {
namespace test {

// Complete retained evidence for one executed event_sync record.
struct LegacyRecordedAction {
  std::size_t sync_index = 0;
  LegacyReferenceSyncEvent event;
  LegacyReferenceActionObservation observation;
  std::string group_frame_id;
  std::vector<std::string> group_sample_ids;
  std::vector<std::string> frontend_frame_ids_after;
  std::vector<std::string> frontend_sample_ids_after;
};

// Complete in-memory result written only after every action validates.
struct LegacyReferenceRunResult {
  LegacyFilterObservation startup_filter;
  LegacyFrontendState startup_frontend;
  LegacyCoordinatorObservation startup_coordinator;
  std::vector<LegacyRecordedAction> actions;
};

// Writes the four action/EKF/IMU/frontend CSV products.
void writeLegacyReferenceTabularOutputs(
    const std::string& output_directory,
    const std::string& case_id,
    const LegacyReferenceRunResult& result);

// Writes the complete point and PCL metadata CSV products.
void writeLegacyReferenceCloudOutputs(
    const std::string& output_directory,
    const std::string& case_id,
    const LegacyReferenceRunResult& result);

// Writes exactly the seven schema-defined CSV files for one case.
void writeLegacyReferenceOutputs(
    const std::string& output_directory,
    const std::string& case_id,
    const LegacyReferenceRunResult& result);

}  // namespace test
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_LEGACY_REFERENCE_OUTPUT_HPP
