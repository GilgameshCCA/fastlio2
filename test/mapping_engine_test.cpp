#include <exception>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

// Verifies the task-2.1 internal API without constructing algorithm state.
void verifyMappingEngineApiContract();
// Verifies task-2.2 formulas and cross-translation-unit linkage.
void verifyMappingMathContract();
// Verifies task-3 local-map ownership against frozen legacy fixtures.
void verifyLocalMapContract();
// Verifies task-3 local-map lifecycle and fixed-trajectory capacity bounds.
void verifyLocalMapLongRunContract();
// Verifies task-4 point-to-plane math and instance-safe IKFoM callables.
void verifyScanToMapContract();
// Verifies task-4 complete IEKF x/P results against frozen fixtures.
void verifyMappingIekfContract();
// Verifies task-4 synchronous engine statuses, proof, results, and faults.
void verifyMappingEngineProcessContract();

// Verifies every frozen mapping input/expected/manifest file before tests.
void verifyMappingFixtureHashes() {
  const std::string command =
      std::string(FAST_LIO_SHA256SUM_EXECUTABLE) +
      " --check SHA256SUMS";
  if (std::system(command.c_str()) != 0) {
    throw std::runtime_error("mapping fixture SHA-256 check failed");
  }
}

// Runs the single ROS-free mapping core test entry required by task 2.3.
int main() {
  try {
    verifyMappingFixtureHashes();
    verifyMappingEngineApiContract();
    verifyMappingMathContract();
    verifyLocalMapContract();
    verifyLocalMapLongRunContract();
    verifyScanToMapContract();
    verifyMappingIekfContract();
    verifyMappingEngineProcessContract();
    std::cout << "mapping engine core contract passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "mapping engine core contract failed: "
              << error.what() << '\n';
    return 1;
  }
}
