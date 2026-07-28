/**
 * Task 1.1 characterization executable for the real legacy ROS 1 frontend.
 *
 * Function: drives the test-only harness through production callbacks,
 * sync_packages(), and the legacy point comparator to record defined timing,
 * grouping, rollback, scan-end, and equal-offset observations.
 *
 * Executable interface: run without arguments. Exit zero means every named
 * characterization passed; a nonzero exit prints the failing observation.
 *
 * Boundaries: this test does not generate phase-two numeric fixtures, propose
 * a new frontend API, or characterize matching, mapping, publishing, and
 * localization. Equal-key identity order remains diagnostic rather than a
 * compatibility oracle.
 *
 * Forbidden use: production targets must not include this translation unit or
 * its harness, copy its assertions into runtime branches, access legacy
 * globals through it, or treat test seams as cross-module mutable interfaces.
 */
#include "legacy_sensor_frontend_harness.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

using fast_lio::test::LegacyFrontendState;
using fast_lio::test::LegacyMeasurementObservation;
using fast_lio::test::LegacySensorFrontendHarness;
using fast_lio::test::LegacySortObservation;

// Stops the characterization test when an observed legacy contract differs.
void require(bool condition, const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

// Compares finite timestamps using the task 1.1 absolute tolerance.
void requireNear(
    double actual,
    double expected,
    const std::string& message) {
  if (!std::isfinite(actual) || !std::isfinite(expected) ||
      std::abs(actual - expected) > 1e-12) {
    std::ostringstream error;
    error << message << ": actual=" << actual
          << " expected=" << expected;
    throw std::runtime_error(error.str());
  }
}

// Locks fixed-offset correction, equal-time acceptance, and IMU rollback.
void testFixedOffsetAndImuRollback() {
  LegacySensorFrontendHarness harness;
  harness.setTimeConfiguration(false, 0.25);
  harness.queueProcessedLidar(20.0, {0.0f, 100.0f});

  requireNear(harness.pushImu(10.0), 9.75, "fixed offset");
  requireNear(harness.pushImu(10.0), 9.75, "equal fixed-offset time");
  LegacyFrontendState state = harness.state();
  require(state.imu_queue_times.size() == 2, "equal IMU was rejected");

  requireNear(harness.pushImu(9.9), 9.65, "rollback trigger time");
  state = harness.state();
  require(state.imu_queue_times.size() == 1, "IMU rollback did not clear");
  requireNear(state.imu_queue_times.front(), 9.65, "rollback sample");
  require(
      state.lidar_queue_times.size() == 1,
      "IMU rollback changed the LiDAR queue");
  requireNear(
      state.fixed_lidar_to_imu_offset, 0.25, "fixed offset retained");
}

// Locks the strict self-sync threshold and old/new corrected time domains.
void testSelfSyncThresholdAndQueuedSamples() {
  LegacySensorFrontendHarness harness;
  harness.setTimeConfiguration(true, 0.25);
  requireNear(harness.pushImu(100.0), 99.75, "pre-sync IMU");

  harness.pushEmptyLidar(100.75);
  LegacyFrontendState state = harness.state();
  require(
      !state.self_sync_established,
      "absolute difference exactly one established self-sync");

  harness.pushEmptyLidar(105.0);
  state = harness.state();
  require(state.self_sync_established, "self-sync was not established");
  requireNear(state.self_sync_offset, 5.35, "self-sync formula");
  require(state.imu_queue_times.size() == 1, "old IMU queue changed");
  requireNear(
      state.imu_queue_times.front(), 99.75, "old IMU was recomputed");

  requireNear(harness.pushImu(100.01), 105.36, "post-sync IMU");
  state = harness.state();
  require(state.imu_queue_times.size() == 2, "positive jump cleared IMU");
  requireNear(state.imu_queue_times[0], 99.75, "old time domain");
  requireNear(state.imu_queue_times[1], 105.36, "new time domain");

  harness.pushEmptyLidar(200.0);
  requireNear(
      harness.state().self_sync_offset,
      5.35,
      "self-sync was established more than once");
}

// Locks the legacy negative self-sync jump and its corrected-time rollback.
void testNegativeSelfSyncJump() {
  LegacySensorFrontendHarness harness;
  harness.setTimeConfiguration(true, 0.0);
  requireNear(harness.pushImu(200.0), 200.0, "pre-jump IMU");
  harness.pushEmptyLidar(190.0);
  requireNear(harness.state().self_sync_offset, -9.9, "negative offset");

  requireNear(harness.pushImu(200.01), 190.11, "negative jump sample");
  const LegacyFrontendState state = harness.state();
  require(
      state.imu_queue_times.size() == 1,
      "negative corrected-time jump did not clear old IMU");
  requireNear(
      state.imu_queue_times.front(), 190.11, "negative trigger kept");
  require(
      state.self_sync_established,
      "IMU rollback unexpectedly reopened self-sync");
}

// Locks all scan-end branches, including the strict half-mean boundary.
void testScanEndBranches() {
  LegacySensorFrontendHarness harness;
  harness.setScanStatistics(0.08, 4);
  harness.queueProcessedLidar(10.0, {0.0f});
  harness.pushImu(10.2);
  LegacyMeasurementObservation result = harness.trySync();
  require(result.ready, "single-point scan was not ready");
  requireNear(result.lidar_end_time, 10.08, "single-point end");
  requireNear(
      harness.state().lidar_mean_scan_time, 0.08, "single-point mean");
  require(
      harness.state().scan_statistics_count == 4,
      "single-point scan updated count");

  harness.reset();
  harness.setScanStatistics(0.08, 4);
  harness.queueProcessedLidar(10.0, {0.0f, 30.0f});
  harness.pushImu(10.2);
  result = harness.trySync();
  require(result.ready, "short-tail scan was not ready");
  requireNear(result.lidar_end_time, 10.08, "short-tail end");
  requireNear(
      harness.state().lidar_mean_scan_time, 0.08, "short-tail mean");
  require(
      harness.state().scan_statistics_count == 4,
      "short-tail scan updated count");

  harness.reset();
  harness.setScanStatistics(0.08, 4);
  harness.queueProcessedLidar(10.0, {0.0f, 40.0f});
  harness.pushImu(10.2);
  result = harness.trySync();
  require(result.ready, "half-mean scan was not ready");
  requireNear(result.lidar_end_time, 10.04, "half-mean branch");
  requireNear(
      harness.state().lidar_mean_scan_time, 0.072, "updated mean");
  require(
      harness.state().scan_statistics_count == 5,
      "half-mean scan did not update count");

  harness.reset();
  harness.queueProcessedLidar(10.0, {0.0f, 60.0f});
  harness.pushImu(10.2);
  result = harness.trySync();
  require(result.ready, "initial-average scan was not ready");
  requireNear(result.lidar_end_time, 10.06, "initial-average end");
  requireNear(
      harness.state().lidar_mean_scan_time, 0.06, "initial average");
  require(
      harness.state().scan_statistics_count == 1,
      "initial-average count");
}

// Locks pending retries, short interruption recovery, and one-frame consume.
void testPendingWaitAndSingleFrameConsumption() {
  LegacySensorFrontendHarness harness;
  harness.queueProcessedLidar(10.0, {0.0f, 100.0f});
  harness.queueProcessedLidar(20.0, {0.0f, 200.0f});
  harness.pushImu(10.05);

  LegacyMeasurementObservation result = harness.trySync();
  require(!result.ready, "incomplete pending frame was emitted");
  LegacyFrontendState state = harness.state();
  require(state.lidar_pending, "LiDAR was not retained as pending");
  require(state.lidar_queue_times.size() == 2, "waiting consumed LiDAR");
  require(state.imu_queue_times.size() == 1, "waiting consumed IMU");
  requireNear(state.pending_lidar_end_time, 10.1, "pending end");
  requireNear(state.lidar_mean_scan_time, 0.1, "pending mean");
  require(state.scan_statistics_count == 1, "pending count");

  result = harness.trySync();
  require(!result.ready, "unchanged retry emitted a frame");
  state = harness.state();
  requireNear(state.lidar_mean_scan_time, 0.1, "retry changed mean");
  require(state.scan_statistics_count == 1, "retry changed count");

  harness.pushImu(10.1);
  harness.pushImu(10.11);
  result = harness.trySync();
  require(result.ready, "completed pending frame was not emitted");
  require(result.imu_times.size() == 2, "current-group IMU count");
  requireNear(result.imu_times[0], 10.05, "first current IMU");
  requireNear(result.imu_times[1], 10.1, "equal current IMU");

  state = harness.state();
  require(!state.lidar_pending, "successful group stayed pending");
  require(state.lidar_queue_times.size() == 1, "more than one frame popped");
  requireNear(state.lidar_queue_times.front(), 20.0, "next frame");
  require(state.imu_queue_times.size() == 1, "future IMU was consumed");
  requireNear(state.imu_queue_times.front(), 10.11, "future IMU");
}

// Locks the two context-dependent equal-to-scan-end legacy outcomes.
void testEqualEndOwnership() {
  LegacySensorFrontendHarness harness;
  harness.queueProcessedLidar(10.0, {0.0f, 100.0f});
  harness.pushImu(10.1);
  LegacyMeasurementObservation result = harness.trySync();
  require(result.ready, "queue-front equal case was not ready");
  require(result.imu_times.empty(), "queue-front equal IMU was consumed");
  require(
      harness.state().imu_queue_times.size() == 1,
      "queue-front equal IMU was removed");

  harness.reset();
  harness.queueProcessedLidar(10.0, {0.0f, 100.0f});
  harness.pushImu(10.05);
  harness.pushImu(10.1);
  result = harness.trySync();
  require(result.ready, "earlier-then-equal case was not ready");
  require(result.imu_times.size() == 2, "equal IMU was not included");
  requireNear(result.imu_times[0], 10.05, "earlier IMU");
  requireNear(result.imu_times[1], 10.1, "included equal IMU");
  require(
      harness.state().imu_queue_times.empty(),
      "included equal IMU remained queued");
}

// Locks the asymmetric LiDAR and IMU rollback state retention.
void testRollbackStateRetention() {
  LegacySensorFrontendHarness harness;
  harness.setScanStatistics(0.2, 2);
  harness.pushImu(10.0);
  harness.pushEmptyLidar(20.0);
  require(!harness.trySync().ready, "future LiDAR unexpectedly ready");
  require(harness.state().lidar_pending, "future LiDAR not pending");

  harness.pushEmptyLidar(19.0);
  LegacyFrontendState state = harness.state();
  require(!state.lidar_pending, "LiDAR rollback kept old pending flag");
  require(state.lidar_queue_times.size() == 1, "LiDAR rollback queue size");
  requireNear(state.lidar_queue_times.front(), 19.0, "rollback LiDAR");
  require(state.imu_queue_times.size() == 1, "LiDAR rollback cleared IMU");
  requireNear(state.lidar_mean_scan_time, 0.2, "LiDAR rollback mean");
  require(
      state.scan_statistics_count == 2,
      "LiDAR rollback reset scan count");

  harness.reset();
  harness.pushEmptyLidar(20.0);
  harness.pushEmptyLidar(20.0);
  state = harness.state();
  require(
      state.lidar_queue_times.size() == 2,
      "equal LiDAR timestamp was treated as rollback");

  harness.reset();
  harness.queueProcessedLidar(20.0, {0.0f, 100.0f});
  harness.pushImu(20.05);
  require(!harness.trySync().ready, "incomplete LiDAR unexpectedly ready");
  require(harness.state().lidar_pending, "incomplete LiDAR not pending");
  harness.pushImu(19.0);
  state = harness.state();
  require(state.lidar_pending, "IMU rollback cleared pending LiDAR");
  require(state.lidar_queue_times.size() == 1, "IMU rollback cleared LiDAR");
  require(state.imu_queue_times.size() == 1, "IMU rollback trigger count");
  requireNear(state.imu_queue_times.front(), 19.0, "IMU rollback trigger");
}

// Locks sort invariants without making equal-key identity order an oracle.
void testDuplicateOffsetSortBoundary() {
  LegacySensorFrontendHarness harness;
  const std::vector<std::pair<float, int>> input{
      {2.0f, 20},
      {1.0f, 10},
      {3.0f, 30},
      {1.0f, 11},
      {0.0f, 0},
      {1.0f, 12}};
  const LegacySortObservation result = harness.sortByOffset(input);

  require(!result.equal_less_forward, "equal comparator forward is true");
  require(!result.equal_less_reverse, "equal comparator reverse is true");
  require(
      std::is_sorted(
          result.sorted_offsets_ms.begin(),
          result.sorted_offsets_ms.end()),
      "legacy sort did not order offsets");

  std::vector<int> identities = result.equal_identity_order;
  std::sort(identities.begin(), identities.end());
  require(
      identities == std::vector<int>({10, 11, 12}),
      "legacy sort lost an equal-offset point");

  std::cout << "[OBSERVE] equal-offset identity order:";
  for (int identity : result.equal_identity_order) {
    std::cout << ' ' << identity;
  }
  std::cout << " (diagnostic only)\n";
}

}  // namespace

// Runs the task 1.1 legacy frontend characterization suite.
int main() {
  try {
    testFixedOffsetAndImuRollback();
    testSelfSyncThresholdAndQueuedSamples();
    testNegativeSelfSyncJump();
    testScanEndBranches();
    testPendingWaitAndSingleFrameConsumption();
    testEqualEndOwnership();
    testRollbackStateRetention();
    testDuplicateOffsetSortBoundary();
  } catch (const std::exception& error) {
    std::cerr << "[FAIL] legacy sensor frontend: " << error.what() << '\n';
    return 1;
  }
  std::cout << "[PASS] legacy sensor frontend characterization\n";
  return 0;
}
