#ifndef FAST_LIO_ROS2_PRODUCTION_OUTPUT_SINK_HPP
#define FAST_LIO_ROS2_PRODUCTION_OUTPUT_SINK_HPP

#include <memory>
#include <optional>

#include "output_sink.hpp"
#include "result_adapter.hpp"
#include "ros_output_publisher.hpp"
#include "runtime_logger.hpp"
#include "runtime_output.hpp"

namespace fast_lio {
namespace ros2 {

/**
 * Serial composition of ROS publication, files/PCD, and runtime logging.
 *
 * ProductionOutputSink implements the eleven frozen result bits, closed event
 * stages, diagnostics slot, cancellation log, and normal lifecycle stages.
 * prepareResult() first completes all message/row preparation without external
 * effects; each later call commits only its named stage and reports the first
 * exact failure to OutputWorker.
 *
 * The sink owns no thread, queue, core state, or ROS input callback. It borrows
 * one core and shared channel for read-only counters, and callers must not use
 * it concurrently, reorder stages, retry failures, or publish outside the
 * RosOutputPublisher boundary.
 */
class ProductionOutputSink final : public OutputSink {
 public:
  // Takes runtime output and borrows fixed serial publication/logging sources.
  ProductionOutputSink(
      std::unique_ptr<RuntimeOutput> runtime_output,
      ResultMessageSelection selection,
      std::shared_ptr<RosOutputPublisher> publisher,
      std::shared_ptr<RuntimeLogSink> log_sink,
      core::FastLioCore& core,
      std::shared_ptr<OutputChannel> channel);

  // Completes pure message/row conversion and freezes enabled result bits.
  ResultPreparation prepareResult(
      const QueuedFrameResult& result) noexcept override;

  // Executes one frozen result publication/file/log stage.
  SinkOutcome consumeResultSink(
      ResultSink sink,
      const QueuedFrameResult& result) noexcept override;

  // Executes one closed session/initialization/terminal event stage.
  SinkOutcome consumeControlEventSink(
      ControlEventSink sink,
      const QueuedControlEvent& event) noexcept override;

  // Logs the typed first producer fault without changing its primary reason.
  SinkOutcome consumeAdapterFault(
      const QueuedAdapterFault& fault) noexcept override;

  // Logs one idle merged input diagnostic snapshot.
  SinkOutcome consumeInputDiagnostics(
      const InputDiagnosticsSnapshot& diagnostics) noexcept override;

  // Logs one already selected output-thread cancellation.
  SinkOutcome consumeCancellation(
      CancellationReason reason) noexcept override;

  // Reports the node latch or invalid context after normal final sinks run.
  std::optional<CancellationReason>
  cancellationReason() const noexcept override;

  // Executes checked final PCD/file flushes and shutdown logging.
  SinkOutcome consumeLifecycleSink(LifecycleSink sink) noexcept override;

  // Copies bounded runtime counters after the worker is joined.
  RuntimeOutputSnapshot runtimeSnapshot() const noexcept;

 private:
  // Conservatively marks a failed logger call as a possible partial effect.
  static SinkOutcome loggerOutcome(bool success) noexcept;

  // Maps runtime status and emits its frozen terminal error at most once.
  SinkOutcome runtimeOutcome(
      RuntimeOutputStatus status,
      std::uint64_t stage_code,
      bool pcd_stage,
      bool earlier_external_effect = false) noexcept;

  // Preserves cancellation or reports/logs one context-valid publish failure.
  SinkOutcome publicationOutcome(
      SinkOutcome outcome,
      std::uint64_t stage_code) noexcept;

  // Logs each newly committed PCD segment after its write and flush succeed.
  SinkOutcome logNewPcdSegments(
      std::uint64_t previous_segment_count) noexcept;

  std::unique_ptr<RuntimeOutput> runtime_output_;
  ResultMessageSelection selection_;
  std::shared_ptr<RosOutputPublisher> publisher_;
  std::shared_ptr<RuntimeLogSink> log_sink_;
  RuntimeLogger logger_;
  core::FastLioCore& core_;
  std::shared_ptr<OutputChannel> channel_;
  std::optional<FrameMessages> prepared_messages_;
};

}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_PRODUCTION_OUTPUT_SINK_HPP
