#include "fast_lio_core_lifecycle_test_support.hpp"

#include "fast_lio/core/fast_lio_core.hpp"
#include "mapping_math.hpp"

#include <ikd-Tree/ikd_Tree.h>

#include <cstddef>
#include <exception>
#include <iostream>

namespace {

using fast_lio::core::CoreLifecycle;
using fast_lio::core::FastLioCore;
using fast_lio::core::StartStatus;
using fast_lio::core::mapping::Point;
using fast_lio::core::test::makeValidCoreConfig;
using fast_lio::core::test::registerRequiredCallbacks;

constexpr std::size_t kMaximumSessionTreeOwnerBytes = 24U * 1024U * 1024U;
constexpr std::size_t kSessionCycles = 100U;

// Stops the red test with one stable diagnostic when a contract is absent.
void require(const bool condition, const char* message) {
  if (!condition) {
    throw message;
  }
}

// Runs repeated complete session-owner lifecycles without retaining callbacks.
void verifySessionLifecycleLoop() {
  for (std::size_t cycle = 0; cycle < kSessionCycles; ++cycle) {
    FastLioCore core(makeValidCoreConfig());
    registerRequiredCallbacks(core, [](const auto&) {});
    require(core.start().status == StartStatus::kSuccess,
            "session loop start failed");
    core.stop();
    require(core.state().lifecycle == CoreLifecycle::kStopped,
            "session loop stop did not release the active lifecycle");
  }
}

}  // namespace

// Proves the legacy per-session fixed tree owner exceeds the D6 storage budget.
int main() {
  try {
    const std::size_t tree_owner_bytes = sizeof(KD_TREE<Point>);
    std::cout << "tree_owner_bytes=" << tree_owner_bytes
              << " owner_limit_bytes=" << kMaximumSessionTreeOwnerBytes
              << " cycles=" << kSessionCycles << '\n';
    verifySessionLifecycleLoop();
    require(tree_owner_bytes <= kMaximumSessionTreeOwnerBytes,
            "per-session fixed ikd owner exceeds the bounded-log budget");
  } catch (const char* message) {
    std::cerr << "phase6_core_session_memory_test: " << message << '\n';
    return 1;
  } catch (const std::exception& error) {
    std::cerr << "phase6_core_session_memory_test: " << error.what() << '\n';
    return 1;
  }
  return 0;
}
