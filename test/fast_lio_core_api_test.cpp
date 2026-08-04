#include "fast_lio/core/fast_lio_core.hpp"

#include <type_traits>

bool verifyFastLioConfigHeaderContract();
bool verifyFastLioResultHeaderContract();

namespace {

using fast_lio::core::ControlEvent;
using fast_lio::core::CoreLifecycle;
using fast_lio::core::CoreState;
using fast_lio::core::EventCallback;
using fast_lio::core::FastLioCore;
using fast_lio::core::FrameResultLease;
using fast_lio::core::ImuSample;
using fast_lio::core::InputDiscontinuityReason;
using fast_lio::core::InputResult;
using fast_lio::core::MapMemoryStatistics;
using fast_lio::core::Mid360Frame;
using fast_lio::core::ResultCallback;
using fast_lio::core::StartResult;
using fast_lio::core::TerminalFaultReason;

using StartSignature = StartResult (FastLioCore::*)();
using StopSignature = void (FastLioCore::*)() noexcept;
using ResultCallbackSignature =
    bool (FastLioCore::*)(ResultCallback);
using EventCallbackSignature =
    bool (FastLioCore::*)(EventCallback);
using LidarSignature = InputResult (FastLioCore::*)(Mid360Frame&&);
using ImuSignature = InputResult (FastLioCore::*)(ImuSample);
using DiscontinuitySignature =
    InputResult (FastLioCore::*)(InputDiscontinuityReason);
using StateSignature = CoreState (FastLioCore::*)() const;

static_assert(!std::is_copy_constructible_v<FastLioCore>);
static_assert(!std::is_copy_assignable_v<FastLioCore>);
static_assert(!std::is_move_constructible_v<FastLioCore>);
static_assert(!std::is_move_assignable_v<FastLioCore>);
static_assert(sizeof(FastLioCore) == sizeof(void*));
static_assert(std::is_same_v<
              decltype(CoreState{}.map_memory),
              MapMemoryStatistics>);
static_assert(std::is_trivially_copyable_v<MapMemoryStatistics>);
static_assert(static_cast<int>(TerminalFaultReason::kInvalidInput) == 0);
static_assert(static_cast<int>(TerminalFaultReason::kImuProcessing) == 1);
static_assert(static_cast<int>(TerminalFaultReason::kPropagationProof) == 2);
static_assert(static_cast<int>(TerminalFaultReason::kSourcePointCapacity) == 3);
static_assert(static_cast<int>(TerminalFaultReason::kMapCommit) == 4);
static_assert(static_cast<int>(TerminalFaultReason::kInternalInvariant) == 5);
static_assert(
    static_cast<int>(TerminalFaultReason::kResultCallbackException) == 6);
static_assert(
    static_cast<int>(TerminalFaultReason::kEventCallbackException) == 7);
static_assert(static_cast<int>(TerminalFaultReason::kMapCapacity) == 8);
static_assert(static_cast<int>(CoreLifecycle::kCreated) == 0);
static_assert(static_cast<int>(CoreLifecycle::kStarting) == 1);
static_assert(static_cast<int>(CoreLifecycle::kRunning) == 2);
static_assert(static_cast<int>(CoreLifecycle::kTerminal) == 3);
static_assert(static_cast<int>(CoreLifecycle::kStopping) == 4);
static_assert(static_cast<int>(CoreLifecycle::kStopped) == 5);
static_assert(
    std::is_same_v<
        decltype(&FastLioCore::setResultCallback),
        ResultCallbackSignature>);
static_assert(
    std::is_same_v<
        decltype(&FastLioCore::setEventCallback),
        EventCallbackSignature>);
static_assert(std::is_same_v<decltype(&FastLioCore::start), StartSignature>);
static_assert(std::is_same_v<decltype(&FastLioCore::stop), StopSignature>);
static_assert(
    std::is_same_v<decltype(&FastLioCore::pushLidar), LidarSignature>);
static_assert(std::is_same_v<decltype(&FastLioCore::pushImu), ImuSignature>);
static_assert(
    std::is_same_v<
        decltype(&FastLioCore::notifyInputDiscontinuity),
        DiscontinuitySignature>);
static_assert(std::is_same_v<decltype(&FastLioCore::state), StateSignature>);
static_assert(
    std::is_same_v<
        ResultCallback,
        std::function<void(FrameResultLease&&)>>);
static_assert(
    std::is_same_v<
        EventCallback,
        std::function<void(const ControlEvent&)>>);

}  // namespace

// Runs the public-header and compile-time API contract checks.
int main() {
  const FastLioCore default_core(
      fast_lio::core::FastLioCoreConfig{});
  const MapMemoryStatistics memory;
  const bool memory_defaults_are_zero =
      memory.published_nodes == 0U &&
      memory.rebuild_candidate_nodes == 0U &&
      memory.detached_old_pending_delete_nodes == 0U &&
      memory.live_nodes == 0U &&
      memory.live_nodes_high_water == 0U &&
      memory.live_nodes_limit == 0U &&
      memory.rebuild_log_operations == 0U &&
      memory.rebuild_log_operations_high_water == 0U &&
      memory.rebuild_log_operations_limit == 0U;
  return memory_defaults_are_zero &&
          verifyFastLioConfigHeaderContract() &&
          verifyFastLioResultHeaderContract()
      ? 0
      : 1;
}
