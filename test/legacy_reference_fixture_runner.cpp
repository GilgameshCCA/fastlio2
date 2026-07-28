#include "legacy_reference_csv.hpp"
#include "legacy_reference_output.hpp"
#include "legacy_reference_protocol.hpp"
#include "legacy_reference_runtime.hpp"

#include <algorithm>
#include <array>
#include <cfenv>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <locale>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

/**
 * Task 1.3 generator for deterministic legacy-equivalence reference fixtures.
 *
 * Public interface:
 *   legacy_reference_fixture_runner <protocol-path> <existing-output-directory>
 *
 * The protocol is strict UTF-8 text with LF line endings and tab-separated
 * fields. Blank lines, CR bytes, a missing final LF, extra fields, non-finite
 * numbers, extra arguments, and records out of order are rejected. Booleans
 * are exactly 0 or 1. All event_index values and point_index values start at
 * zero and increase by one. The fixed record order and exact columns are:
 *
 * schema,fast_lio_legacy_reference_v1
 * case,case_id,legacy_equivalence
 * preprocess,feature_enabled,scan_lines,blind_metres,point_filter_num
 * time,self_sync_enabled,fixed_offset_seconds
 * capacity,max_lidar_frames_including_pending,max_points_per_frame,
 *          max_total_points_including_pending,max_imu_samples
 * imu_noise,gyr_x,gyr_y,gyr_z,acc_x,acc_y,acc_z,bg_x,bg_y,bg_z,
 *           ba_x,ba_y,ba_z
 * extrinsic,t_x,t_y,t_z,r00,r01,r02,r10,r11,r12,r20,r21,r22
 * process_noise_diagonal,q0,...,q11
 * initial_state,pos3,rotation_row_major9,extrinsic_rotation_row_major9,
 *               extrinsic_translation3,velocity3,bg3,ba3,gravity3
 * initial_covariance_diagonal,p0,...,p22
 * initial_frontend,lidar_pending,self_sync_established,self_sync_offset,
 *                  last_lidar_valid,last_lidar_value,
 *                  last_corrected_imu_valid,last_corrected_imu_value,
 *                  lidar_mean_scan_time,scan_statistics_count,epoch,
 *                  queued_frame_count,queued_point_count,queued_imu_count,
 *                  lidar_callback_count,imu_callback_count
 * initial_processor,fresh,need_init,init_iter,mean_acc3,mean_gyr3,
 *                   angvel_last3,acc_s_last3,previous_imu_valid,
 *                   previous_lidar_end_valid,pose_count,first_lidar_valid,
 *                   first_lidar_value
 * initial_coordinator,first_scan,first_lidar_valid,first_lidar_value,
 *                     processor_call_count,processor_received_group,
 *                     fault_latched
 *
 * The remaining records are ordered events:
 * event_imu,event_index,sample_id,time,acc_x,acc_y,acc_z,gyr_x,gyr_y,gyr_z
 * event_lidar,event_index,frame_id,time,raw_point_count
 * point,point_index,x,y,z,reflectivity,tag,line,offset_time_ns
 * expected_preprocessed,count,raw_point_index,...
 * event_sync,event_index,expected_action,expected_output_written
 * end
 *
 * One event_lidar is followed immediately by exactly raw_point_count point
 * rows and one expected_preprocessed row. Its nonempty, unique, in-range raw
 * indices define the exact preprocessing output order. It may then carry this
 * test-only preservation probe:
 * cloud_override,header_seq,header_stamp,header_frame_id,width,height,
 *                is_dense,origin_x,origin_y,origin_z,origin_w,
 *                orientation_x,orientation_y,orientation_z,orientation_w
 * point_override,point_index,normal_x,normal_y,normal_z
 *
 * Exactly width*height point_override rows follow cloud_override. The runner
 * applies the override only after the real callback/preprocessor, validates
 * that the processed point count is unchanged, and provides no interface for
 * overriding x/y/z, intensity, curvature, or point count.
 * The final event before end must be event_sync so every callback mutation is
 * represented by a complete post-action state snapshot.
 *
 * expected_action is one of not_ready, first_scan_continue, processor_called.
 * The old Process method returns void, so the generator does not invent the
 * new processor's initializing/propagated/fault states or processed_end_time.
 * expected_output_written is checked against a test-owned empty output cloud.
 *
 * Exactly seven CSV files with LF endings are written: <case>_steps.csv,
 * <case>_group_imus.csv, <case>_ekf_states.csv,
 * <case>_ekf_covariances.csv, <case>_points.csv,
 * <case>_cloud_metadata.csv, and <case>_frontend_states.csv. Their headers
 * define fixed column order. cloud_kind is input/output; cloud_scope
 * distinguishes group, processor, frontend_queue, and frontend_pending.
 * steps.csv records event_epoch_id and a ready-only group_epoch_valid/id;
 * frontend_states.csv repeats epoch_id on every row. These values belong to
 * the test-local coordinator initialized by initial_frontend.epoch. Normal
 * legacy-equivalence cases contain no F/X event, so it remains constant; this
 * does not claim that the old production globals exposed an epoch field.
 *
 * Boundaries: every invocation runs exactly one case and creates a fresh
 * legacy frontend harness, ImuProcess, IKFoM filter, output cloud, and local
 * first-scan coordinator. It invokes real callbacks, sync_packages(), and the
 * public old Process method. This executable is generation-only, must not be
 * installed, and must not be linked or reused by production code.
 */
namespace fast_lio {
namespace test {
namespace {

// Identity retained alongside one corrected IMU queue entry.
struct QueuedImuIdentity {
  std::string sample_id;
  LegacyImuObservation sample;
};

// Compares one observed IMU to the identity queue without tolerances.
bool sameImu(
    const LegacyImuObservation& left,
    const LegacyImuObservation& right) {
  return left.timestamp_seconds == right.timestamp_seconds &&
      left.linear_acceleration == right.linear_acceleration &&
      left.angular_velocity == right.angular_velocity;
}

// Verifies that every double in a fixed array is finite.
template <std::size_t Size>
void requireFiniteArray(
    const std::array<double, Size>& values,
    const std::string& context) {
  if (!std::all_of(
          values.begin(), values.end(),
          [](double value) { return std::isfinite(value); })) {
    throw std::runtime_error(context + " contains NaN or Inf");
  }
}

// Verifies all semantic and metadata floating fields in a cloud are finite.
void requireFiniteCloud(
    const LegacyPointCloudObservation& cloud,
    const std::string& context) {
  const auto finiteFloat = [](float value) {
    return std::isfinite(value);
  };
  if (!std::all_of(
          cloud.sensor_origin.begin(),
          cloud.sensor_origin.end(),
          finiteFloat) ||
      !std::all_of(
          cloud.sensor_orientation_xyzw.begin(),
          cloud.sensor_orientation_xyzw.end(),
          finiteFloat)) {
    throw std::runtime_error(
        context + " has non-finite PCL metadata");
  }
  for (const LegacyPointObservation& point : cloud.points) {
    const std::array<float, 8> values{
        point.x, point.y, point.z, point.intensity,
        point.normal_x, point.normal_y, point.normal_z,
        point.curvature};
    if (!std::all_of(values.begin(), values.end(), finiteFloat)) {
      throw std::runtime_error(context + " has a non-finite point");
    }
  }
}

// Checks one observed input cloud against its ordered raw-point oracle.
void requireExpectedPreprocessedCloud(
    const LegacyReferenceLidarEvent& source,
    const LegacyPointCloudObservation& cloud,
    const std::string& context) {
  const auto& expected =
      source.expected_preprocessed_point_indices;
  if (cloud.points.size() != expected.size()) {
    throw std::runtime_error(
        context + " point count differs from expected preprocessing");
  }
  for (std::size_t index = 0; index < expected.size(); ++index) {
    const LegacyRawMid360Point& raw =
        source.points.at(expected[index]);
    const LegacyPointObservation& point = cloud.points[index];
    if (point.x != raw.x ||
        point.y != raw.y ||
        point.z != raw.z ||
        point.intensity != static_cast<float>(raw.reflectivity) ||
        point.curvature != raw.offset_time_ns / 1000000.0F) {
      throw std::runtime_error(
          context + " point values or order differ from raw input");
    }
  }

  if (source.cloud_override.has_value()) {
    const LegacyPointCloudOverride& override_values =
        *source.cloud_override;
    if (cloud.header_sequence != override_values.header_sequence ||
        cloud.header_stamp != override_values.header_stamp ||
        cloud.header_frame_id != override_values.header_frame_id ||
        cloud.width != override_values.width ||
        cloud.height != override_values.height ||
        cloud.is_dense != override_values.is_dense ||
        cloud.sensor_origin != override_values.sensor_origin ||
        cloud.sensor_orientation_xyzw !=
            override_values.sensor_orientation_xyzw ||
        cloud.points.size() != override_values.point_normals.size()) {
      throw std::runtime_error(
          context + " metadata differs from cloud override");
    }
    for (std::size_t index = 0; index < cloud.points.size(); ++index) {
      const LegacyPointObservation& point = cloud.points[index];
      const std::array<float, 3>& normal =
          override_values.point_normals[index];
      if (point.normal_x != normal[0] ||
          point.normal_y != normal[1] ||
          point.normal_z != normal[2]) {
        throw std::runtime_error(
            context + " normals differ from cloud override");
      }
    }
    return;
  }

  const std::array<float, 4> zero_origin{};
  const std::array<float, 4> identity_orientation{
      {0.0F, 0.0F, 0.0F, 1.0F}};
  if (cloud.header_sequence != 0 ||
      cloud.header_stamp != 0 ||
      !cloud.header_frame_id.empty() ||
      cloud.width != expected.size() ||
      cloud.height != 1 ||
      !cloud.is_dense ||
      cloud.sensor_origin != zero_origin ||
      cloud.sensor_orientation_xyzw != identity_orientation) {
    throw std::runtime_error(
        context + " metadata differs from preprocessing defaults");
  }
  for (const LegacyPointObservation& point : cloud.points) {
    if (point.normal_x != 0.0F ||
        point.normal_y != 0.0F ||
        point.normal_z != 0.0F) {
      throw std::runtime_error(
          context + " default preprocessing normals are not zero");
    }
  }
}

// Verifies that a complete IKFoM snapshot contains no NaN or Inf.
void requireFiniteFilter(
    const LegacyFilterObservation& filter,
    const std::string& context) {
  requireFiniteArray(filter.position, context);
  requireFiniteArray(filter.rotation_row_major, context);
  requireFiniteArray(filter.extrinsic_rotation_row_major, context);
  requireFiniteArray(filter.extrinsic_translation, context);
  requireFiniteArray(filter.velocity, context);
  requireFiniteArray(filter.gyroscope_bias, context);
  requireFiniteArray(filter.accelerometer_bias, context);
  requireFiniteArray(filter.gravity, context);
  requireFiniteArray(filter.covariance_row_major, context);
}

// Verifies all numeric fields copied from the legacy frontend.
void requireFiniteFrontend(
    const LegacyFrontendState& frontend,
    const std::string& context) {
  const std::array<double, 6> scalar_values{
      frontend.fixed_lidar_to_imu_offset,
      frontend.self_sync_offset,
      frontend.last_lidar_time,
      frontend.last_corrected_imu_time,
      frontend.lidar_mean_scan_time,
      frontend.pending_lidar_end_time};
  requireFiniteArray(scalar_values, context);
  for (const auto& frame : frontend.lidar_queue) {
    if (!std::isfinite(frame.begin_time_seconds)) {
      throw std::runtime_error(context + " has non-finite LiDAR time");
    }
    requireFiniteCloud(frame.cloud, context + " queued LiDAR");
  }
  for (const LegacyImuObservation& imu : frontend.imu_queue) {
    if (!std::isfinite(imu.timestamp_seconds)) {
      throw std::runtime_error(context + " has non-finite IMU time");
    }
    requireFiniteArray(imu.linear_acceleration, context);
    requireFiniteArray(imu.angular_velocity, context);
  }
  if (frontend.lidar_pending) {
    requireFiniteCloud(frontend.pending_lidar, context + " pending LiDAR");
  }
}

// Resolves grouped identities and removes the consumed queue prefix.
std::vector<std::string> consumeGroupedImuIdentities(
    const LegacyMeasurementObservation& measurement,
    std::vector<QueuedImuIdentity>& queued) {
  std::vector<std::string> identities;
  for (const LegacyImuObservation& grouped : measurement.imu_samples) {
    if (queued.empty() || !sameImu(queued.front().sample, grouped)) {
      throw std::runtime_error(
          "grouped legacy IMU does not match source identity order");
    }
    identities.push_back(queued.front().sample_id);
    queued.erase(queued.begin());
  }
  return identities;
}

// Verifies queued clouds and copies all remaining source identities.
void captureRemainingIdentities(
    const LegacyFrontendState& frontend,
    const std::vector<const LegacyReferenceLidarEvent*>& queued_lidars,
    const std::vector<QueuedImuIdentity>& queued_imu_ids,
    LegacyRecordedAction& record) {
  if (queued_lidars.size() != frontend.lidar_queue.size() ||
      queued_imu_ids.size() != frontend.imu_queue.size()) {
    throw std::runtime_error(
        "test identity queues diverged from legacy frontend queues");
  }
  for (std::size_t index = 0; index < queued_lidars.size(); ++index) {
    const LegacyReferenceLidarEvent& source = *queued_lidars[index];
    requireExpectedPreprocessedCloud(
        source,
        frontend.lidar_queue[index].cloud,
        "frontend queue " + source.frame_id);
    record.frontend_frame_ids_after.push_back(source.frame_id);
  }
  if (frontend.lidar_pending) {
    if (queued_lidars.empty()) {
      throw std::runtime_error(
          "pending legacy LiDAR lacks a source frame identity");
    }
    requireExpectedPreprocessedCloud(
        *queued_lidars.front(),
        frontend.pending_lidar,
        "frontend pending " + queued_lidars.front()->frame_id);
  }
  for (std::size_t index = 0; index < queued_imu_ids.size(); ++index) {
    if (!sameImu(queued_imu_ids[index].sample, frontend.imu_queue[index])) {
      throw std::runtime_error(
          "queued IMU identity differs from legacy frontend");
    }
    record.frontend_sample_ids_after.push_back(
        queued_imu_ids[index].sample_id);
  }
}

// Executes one case through the real legacy callbacks, sync, and processor.
LegacyReferenceRunResult executeCase(
    const LegacyReferenceProtocolCase& fixture) {
  LegacyReferenceRuntime runtime(fixture.configuration);
  LegacyReferenceRunResult result;
  result.startup_filter = runtime.filterState();
  result.startup_frontend = runtime.frontendState();
  result.startup_coordinator = runtime.coordinatorState();
  requireFiniteFilter(result.startup_filter, "startup EKF");
  requireFiniteFrontend(result.startup_frontend, "startup frontend");

  std::vector<const LegacyReferenceLidarEvent*> queued_lidars;
  std::vector<QueuedImuIdentity> queued_imu_ids;
  std::size_t sync_index = 0;
  for (const LegacyReferenceProtocolEvent& event : fixture.events) {
    if (const auto* imu =
            std::get_if<LegacyReferenceImuEvent>(&event)) {
      QueuedImuIdentity identity;
      identity.sample_id = imu->sample_id;
      identity.sample.timestamp_seconds = runtime.pushImu(imu->sample);
      identity.sample.linear_acceleration =
          imu->sample.linear_acceleration;
      identity.sample.angular_velocity =
          imu->sample.angular_velocity;
      queued_imu_ids.push_back(std::move(identity));
      continue;
    }
    if (const auto* lidar =
            std::get_if<LegacyReferenceLidarEvent>(&event)) {
      runtime.pushLidar(lidar->timestamp_seconds, lidar->points);
      if (lidar->cloud_override.has_value()) {
        runtime.overrideNewestLidarCloud(*lidar->cloud_override);
      }
      queued_lidars.push_back(lidar);
      continue;
    }

    const auto& sync = std::get<LegacyReferenceSyncEvent>(event);
    LegacyRecordedAction record;
    record.sync_index = sync_index++;
    record.event = sync;
    record.observation = runtime.poll(
        sync.expected_action, sync.expected_output_written);
    if (record.observation.measurement.lidar_selected) {
      if (queued_lidars.empty()) {
        throw std::runtime_error(
            "selected legacy LiDAR lacks a source frame identity");
      }
      const LegacyReferenceLidarEvent& source = *queued_lidars.front();
      record.group_frame_id = source.frame_id;
      requireExpectedPreprocessedCloud(
          source,
          record.observation.measurement.lidar,
          "selected group " + source.frame_id);
    }
    if (record.observation.measurement.ready) {
      record.group_sample_ids = consumeGroupedImuIdentities(
          record.observation.measurement, queued_imu_ids);
      if (queued_lidars.empty()) {
        throw std::runtime_error(
            "ready legacy group lacks a source frame identity");
      }
      queued_lidars.erase(queued_lidars.begin());
    }

    captureRemainingIdentities(
        record.observation.frontend_after,
        queued_lidars,
        queued_imu_ids,
        record);
    requireFiniteFilter(
        record.observation.filter_after,
        "EKF after sync " + std::to_string(record.sync_index));
    requireFiniteFrontend(
        record.observation.frontend_after,
        "frontend after sync " + std::to_string(record.sync_index));
    requireFiniteCloud(
        record.observation.measurement.lidar,
        "group input after sync " + std::to_string(record.sync_index));
    requireFiniteCloud(
        record.observation.processor_output,
        "processor output after sync " +
            std::to_string(record.sync_index));
    result.actions.push_back(std::move(record));
  }
  return result;
}

// Runs one validated CLI invocation and writes only fully validated results.
int run(int argc, char** argv) {
  if (argc != 3) {
    throw std::runtime_error(
        "usage: legacy_reference_fixture_runner "
        "<protocol-path> <existing-output-directory>");
  }
  std::locale::global(std::locale::classic());
  if (std::fesetround(FE_TONEAREST) != 0 ||
      std::fegetround() != FE_TONEAREST) {
    throw std::runtime_error("cannot establish FE_TONEAREST");
  }
  requireLegacyOutputDirectory(argv[2]);
  const LegacyReferenceProtocolCase fixture =
      parseLegacyReferenceProtocol(argv[1]);
  const LegacyReferenceRunResult result = executeCase(fixture);
  writeLegacyReferenceOutputs(
      argv[2], fixture.case_id, result);
  return 0;
}

}  // namespace
}  // namespace test
}  // namespace fast_lio

// Converts generation exceptions into a concise nonzero CLI result.
int main(int argc, char** argv) {
  try {
    return fast_lio::test::run(argc, argv);
  } catch (const std::exception& error) {
    std::cerr << "legacy reference fixture generation failed: "
              << error.what() << '\n';
    return 1;
  }
}
