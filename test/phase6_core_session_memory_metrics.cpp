#include "phase6_core_session_memory_metrics.hpp"

#include <features.h>
#include <malloc.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <numeric>
#include <sstream>
#include <string>

namespace fast_lio {
namespace core {
namespace test {
namespace {

constexpr auto kProcessSamplePeriod = std::chrono::milliseconds(200);
constexpr std::size_t kMaximumProcessSamples = 4096U;

// Stops metric evaluation with one stable diagnostic.
void requireMetric(const bool condition, const char* message) {
  if (!condition) {
    throw message;
  }
}

// Reads one named KiB field from a Linux proc text file.
std::optional<std::uint64_t> readProcKib(
    const char* path,
    const char* key) {
  std::ifstream input(path);
  if (!input) {
    return std::nullopt;
  }
  std::string line;
  const std::string prefix = std::string(key) + ':';
  while (std::getline(input, line)) {
    if (line.rfind(prefix, 0U) != 0U) {
      continue;
    }
    std::istringstream value(line.substr(prefix.size()));
    std::uint64_t kib = 0;
    value >> kib;
    return value ? std::optional<std::uint64_t>{kib} : std::nullopt;
  }
  return std::nullopt;
}

// Returns one linearly interpolated quantile from a copied sample set.
double quantile(std::vector<double> values, const double probability) {
  requireMetric(!values.empty(), "session envelope metric has no samples");
  std::sort(values.begin(), values.end());
  const double position =
      static_cast<double>(values.size() - 1U) * probability;
  const std::size_t lower = static_cast<std::size_t>(std::floor(position));
  const std::size_t upper = static_cast<std::size_t>(std::ceil(position));
  const double weight = position - static_cast<double>(lower);
  return values[lower] * (1.0 - weight) + values[upper] * weight;
}

// Computes an OLS slope and its normal-approximation upper 95% bound.
std::pair<double, double> slopeEstimate(
    const std::vector<std::pair<double, double>>& points) {
  requireMetric(
      points.size() >= 3U, "session envelope has too few trend windows");
  const double origin = points.front().first;
  std::vector<double> minutes;
  minutes.reserve(points.size());
  for (const auto& point : points) {
    minutes.push_back((point.first - origin) / 60.0);
  }
  const double mean_x = std::accumulate(
      minutes.begin(), minutes.end(), 0.0) /
      static_cast<double>(minutes.size());
  double mean_y = 0.0;
  for (const auto& point : points) {
    mean_y += point.second;
  }
  mean_y /= static_cast<double>(points.size());

  double denominator = 0.0;
  double numerator = 0.0;
  for (std::size_t index = 0; index < points.size(); ++index) {
    const double centered_x = minutes[index] - mean_x;
    denominator += centered_x * centered_x;
    numerator += centered_x * (points[index].second - mean_y);
  }
  if (denominator == 0.0) {
    return {0.0, 0.0};
  }
  const double slope = numerator / denominator;
  double residual = 0.0;
  for (std::size_t index = 0; index < points.size(); ++index) {
    const double error = points[index].second - mean_y -
        slope * (minutes[index] - mean_x);
    residual += error * error;
  }
  const double standard_error = std::sqrt(
      residual /
      static_cast<double>(points.size() - 2U) /
      denominator);
  return {slope, slope + 1.96 * standard_error};
}

}  // namespace

// Borrows one bounded destination that outlives this sampler.
ProcessSampler::ProcessSampler(
    std::vector<ProcessMemoryObservation>& samples)
    : samples_(samples) {}

// Stops and joins a started sampler before releasing its borrow.
ProcessSampler::~ProcessSampler() {
  stop();
}

// Starts one sampling thread at the supplied monotonic origin.
void ProcessSampler::start(
    const std::chrono::steady_clock::time_point origin) {
  active_.store(true);
  thread_ = std::thread([this, origin] {
    auto next_sample = origin;
    while (active_.load()) {
      std::this_thread::sleep_until(next_sample);
      if (samples_.size() >= kMaximumProcessSamples) {
        overflowed_.store(true);
        active_.store(false);
        break;
      }
      samples_.push_back(observeProcessMemory());
      sample_count_.store(samples_.size());
      next_sample += kProcessSamplePeriod;
    }
  });
}

// Returns the completed prefix without reading the writer-owned vector.
std::size_t ProcessSampler::sampleCount() const noexcept {
  return sample_count_.load();
}

// Returns whether sampling stopped at the fixed observation boundary.
bool ProcessSampler::overflowed() const noexcept {
  return overflowed_.load();
}

// Stops and joins once; repeated calls are harmless.
void ProcessSampler::stop() {
  active_.store(false);
  if (thread_.joinable()) {
    thread_.join();
  }
}

// Captures active glibc heap bytes plus identity-local RSS and PSS.
ProcessMemoryObservation observeProcessMemory() {
#if __GLIBC_PREREQ(2, 33)
  const struct mallinfo2 heap = mallinfo2();
#else
  const struct mallinfo heap = mallinfo();
#endif
  const std::optional<std::uint64_t> rss =
      readProcKib("/proc/self/status", "VmRSS");
  const std::optional<std::uint64_t> rss_anon =
      readProcKib("/proc/self/status", "RssAnon");
  requireMetric(
      rss.has_value() && rss_anon.has_value(),
      "session envelope could not read VmRSS or RssAnon");
  return {
      std::chrono::steady_clock::now(),
      static_cast<std::uint64_t>(heap.uordblks) / 1024U,
      *rss,
      *rss_anon,
      readProcKib("/proc/self/smaps_rollup", "Pss"),
      readProcKib("/proc/self/smaps_rollup", "Anonymous")};
}

// Returns the median used by fixed nonoverlapping trend windows.
double medianMetric(std::vector<double> values) {
  return quantile(std::move(values), 0.5);
}

// Summarizes post-warmup values with explicit rolling and trend windows.
MetricEnvelope summarizeMetric(
    const std::vector<ProcessMemoryObservation>& samples,
    const std::vector<double>& values,
    const std::size_t warmup_sample_count,
    const std::size_t rolling_window_size,
    const std::size_t rolling_window_step,
    const std::size_t trend_window_size) {
  requireMetric(
      samples.size() == values.size() &&
          values.size() > warmup_sample_count,
      "session envelope sample count differs");
  std::vector<double> evaluation(
      values.begin() + warmup_sample_count, values.end());

  std::vector<double> rolling_p99;
  for (std::size_t begin = 0;
       begin + rolling_window_size <= evaluation.size();
       begin += rolling_window_step) {
    rolling_p99.push_back(quantile(
        std::vector<double>(
            evaluation.begin() + begin,
            evaluation.begin() + begin + rolling_window_size),
        0.99));
  }
  requireMetric(
      rolling_p99.size() >= 6U,
      "session envelope has too few rolling windows");

  std::vector<std::pair<double, double>> trend;
  for (std::size_t begin = 0;
       begin + trend_window_size <= evaluation.size();
       begin += trend_window_size) {
    std::vector<double> window(
        evaluation.begin() + begin,
        evaluation.begin() + begin + trend_window_size);
    const auto center = samples[
        warmup_sample_count + begin + trend_window_size / 2U].time;
    trend.emplace_back(
        std::chrono::duration<double>(center.time_since_epoch()).count(),
        medianMetric(std::move(window)));
  }

  const double first_three = medianMetric(
      std::vector<double>(rolling_p99.begin(), rolling_p99.begin() + 3U));
  const double last_three = medianMetric(
      std::vector<double>(rolling_p99.end() - 3U, rolling_p99.end()));
  const auto slope = slopeEstimate(trend);
  return {
      quantile(evaluation, 0.99),
      *std::max_element(evaluation.begin(), evaluation.end()),
      *std::max_element(rolling_p99.begin(), rolling_p99.end()),
      slope.first,
      slope.second,
      last_three - first_three};
}

}  // namespace test
}  // namespace core
}  // namespace fast_lio
