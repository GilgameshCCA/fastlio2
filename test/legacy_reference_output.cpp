#include "legacy_reference_output.hpp"

/**
 * Test-only orchestration of the fixed seven-file output contract.
 *
 * This small boundary keeps file-count ownership in one place while delegating
 * fixed schemas to the tabular and cloud serializers.
 */
namespace fast_lio {
namespace test {

void writeLegacyReferenceOutputs(
    const std::string& output_directory,
    const std::string& case_id,
    const LegacyReferenceRunResult& result) {
  writeLegacyReferenceTabularOutputs(
      output_directory, case_id, result);
  writeLegacyReferenceCloudOutputs(
      output_directory, case_id, result);
}

}  // namespace test
}  // namespace fast_lio
