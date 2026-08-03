#pragma once

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <thread>
#include <utility>
#include <vector>

namespace fast_lio {
namespace core {
namespace test {

/**
 * Test-only process-memory sampling and D6-4 summary contract.
 *
 * Callers provide bounded sample storage, start/stop ProcessSampler, and pass
 * one value series to summarizeMetric(). For example, RSS values and their
 * matching observations produce rolling P99, OLS trend, and first/last-window
 * results. This Linux/glibc support module is linked only into the phase-six
 * test executable; production modules must not call it or retain its samples.
 */

/** One process observation at a monotonic-time ownership boundary. */
struct ProcessMemoryObservation {
  std::chrono::steady_clock::time_point time;
  std::uint64_t active_heap_kib = 0;
  std::uint64_t rss_kib = 0;
  std::uint64_t rss_anon_kib = 0;
  std::optional<std::uint64_t> pss_kib;
  std::optional<std::uint64_t> anonymous_kib;
};

/** D6-4 values derived from one post-warmup process metric. */
struct MetricEnvelope {
  double p99 = 0.0;
  double maximum = 0.0;
  double rolling_p99_maximum = 0.0;
  double slope_kib_per_minute = 0.0;
  double slope_upper_95_kib_per_minute = 0.0;
  double first_last_p99_delta_kib = 0.0;
};

/** Exception-safe 200 ms observer for one fixed evaluation interval. */
class ProcessSampler {
 public:
  // Borrows one bounded destination that outlives this sampler.
  explicit ProcessSampler(std::vector<ProcessMemoryObservation>& samples);

  // Stops and joins a started sampler before releasing its borrow.
  ~ProcessSampler();

  // Starts one sampling thread at the supplied monotonic origin.
  void start(std::chrono::steady_clock::time_point origin);

  // Returns the completed prefix without reading the writer-owned vector.
  std::size_t sampleCount() const noexcept;

  // Returns whether sampling stopped at the fixed 4096-observation boundary.
  bool overflowed() const noexcept;

  // Stops and joins once; repeated calls are harmless.
  void stop();

  // A live sampler cannot duplicate its borrowed destination or thread.
  ProcessSampler(const ProcessSampler&) = delete;

  // A live sampler cannot replace its borrowed destination or thread.
  ProcessSampler& operator=(const ProcessSampler&) = delete;

 private:
  std::vector<ProcessMemoryObservation>& samples_;
  std::atomic<bool> active_{false};
  std::atomic<bool> overflowed_{false};
  std::atomic<std::size_t> sample_count_{0U};
  std::thread thread_;
};

// Captures active glibc heap bytes plus identity-local RSS and PSS.
ProcessMemoryObservation observeProcessMemory();

// Returns the median used by fixed nonoverlapping trend windows.
double medianMetric(std::vector<double> values);

// Summarizes post-warmup values with explicit rolling and trend windows.
MetricEnvelope summarizeMetric(
    const std::vector<ProcessMemoryObservation>& samples,
    const std::vector<double>& values,
    std::size_t warmup_sample_count,
    std::size_t rolling_window_size,
    std::size_t rolling_window_step,
    std::size_t trend_window_size);

}  // namespace test
}  // namespace core
}  // namespace fast_lio
