#include "runtime_output_internal.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cstddef>
#include <filesystem>
#include <limits>
#include <memory>
#include <string>

namespace fast_lio {
namespace ros2 {
namespace {

constexpr std::size_t kPcdFieldsPerPoint = 8;
constexpr std::size_t kPcdChunkPoints = 1024;

constexpr char kPcdHeaderPrefix[] =
    "# .PCD v0.7 - Point Cloud Data file format\n"
    "VERSION 0.7\n"
    "FIELDS x y z intensity normal_x normal_y normal_z curvature\n"
    "SIZE 4 4 4 4 4 4 4 4\n"
    "TYPE F F F F F F F F\n"
    "COUNT 1 1 1 1 1 1 1 1\n"
    "WIDTH ";
constexpr char kPcdHeaderMiddle[] =
    "\nHEIGHT 1\n"
    "VIEWPOINT 0 0 0 1 0 0 0\n"
    "POINTS ";
constexpr char kPcdHeaderSuffix[] = "\nDATA binary\n";

// Rebuilds one exact PCD v0.7 header in retained string capacity.
void preparePcdHeader(
    const std::size_t point_count,
    std::string& output) {
  std::array<char, std::numeric_limits<std::size_t>::digits10 + 2U>
      count_text{};
  const auto converted = std::to_chars(
      count_text.data(),
      count_text.data() + count_text.size(),
      point_count);
  const std::size_t count_size = static_cast<std::size_t>(
      converted.ptr - count_text.data());
  output.clear();
  output.reserve(
      sizeof(kPcdHeaderPrefix) + sizeof(kPcdHeaderMiddle) +
      sizeof(kPcdHeaderSuffix) + 2U * count_size);
  output.append(kPcdHeaderPrefix, sizeof(kPcdHeaderPrefix) - 1U);
  output.append(count_text.data(), count_size);
  output.append(kPcdHeaderMiddle, sizeof(kPcdHeaderMiddle) - 1U);
  output.append(count_text.data(), count_size);
  output.append(kPcdHeaderSuffix, sizeof(kPcdHeaderSuffix) - 1U);
}

// Packs one bounded chunk in the manifest's exact field order.
std::size_t packPcdChunk(
    const std::vector<core::PointCloudView::Point>& points,
    std::size_t first,
    std::array<float, kPcdFieldsPerPoint * kPcdChunkPoints>& packed) {
  const std::size_t count = std::min(
      kPcdChunkPoints, points.size() - first);
  for (std::size_t index = 0; index < count; ++index) {
    const auto& point = points[first + index];
    const std::size_t offset = index * kPcdFieldsPerPoint;
    packed[offset] = point.x;
    packed[offset + 1U] = point.y;
    packed[offset + 2U] = point.z;
    packed[offset + 3U] = point.intensity;
    packed[offset + 4U] = point.normal_x;
    packed[offset + 5U] = point.normal_y;
    packed[offset + 6U] = point.normal_z;
    packed[offset + 7U] = point.curvature;
  }
  return count;
}

}  // namespace

// Appends one dense result and writes any reached bounded PCD segment.
RuntimeOutputStatus RuntimeOutput::appendPcd(
    const core::FrameResult& result) noexcept {
  if (!impl_->options.pcd_enabled) {
    return RuntimeOutputStatus::kSuccess;
  }
  if (!impl_->prepared_valid || !impl_->retained_committed ||
      result.session_id != impl_->active_session_id ||
      (result.undistorted_world.size != 0U &&
       result.undistorted_world.data == nullptr)) {
    return RuntimeOutputStatus::kInvalidResult;
  }
  if (result.undistorted_world.size > kMaximumPcdPoints) {
    return RuntimeOutputStatus::kPcdFramePointLimit;
  }

  const bool exceeds_frame_limit =
      impl_->pcd_frames + 1U > kMaximumPcdFrames;
  const bool exceeds_point_limit =
      result.undistorted_world.size >
      kMaximumPcdPoints - impl_->pcd_points.size();
  if (impl_->pcd_frames != 0U &&
      (exceeds_frame_limit || exceeds_point_limit)) {
    const RuntimeOutputStatus flushed = flushPcdSegment();
    if (flushed != RuntimeOutputStatus::kSuccess) {
      return flushed;
    }
  }

  try {
    if (result.undistorted_world.size != 0U) {
      impl_->pcd_points.insert(
          impl_->pcd_points.end(),
          result.undistorted_world.begin(),
          result.undistorted_world.end());
    }
  } catch (...) {
    return RuntimeOutputStatus::kPreparationFailed;
  }
  ++impl_->pcd_frames;
  if (impl_->pcd_frames >=
          static_cast<std::size_t>(impl_->options.pcd_interval) ||
      impl_->pcd_frames >= kMaximumPcdFrames ||
      impl_->pcd_points.size() >= kMaximumPcdPoints) {
    return flushPcdSegment();
  }
  return RuntimeOutputStatus::kSuccess;
}

// Writes and clears the current nonempty finite PCD segment.
RuntimeOutputStatus RuntimeOutput::flushPcdSegment() noexcept {
  if (!impl_->options.pcd_enabled || impl_->pcd_frames == 0U) {
    return RuntimeOutputStatus::kSuccess;
  }
  try {
    const std::filesystem::path path =
        impl_->root / "PCD" /
        ("scans_" + std::to_string(impl_->active_session_id) + "_" +
         std::to_string(impl_->pcd_segment_index) + ".pcd");
    std::unique_ptr<RuntimeFile> file =
        impl_->files->open(path, RuntimeFileMode::kBinary);
    if (!file) {
      return RuntimeOutputStatus::kPcdWriteFailed;
    }

    preparePcdHeader(impl_->pcd_points.size(), impl_->pcd_header);
    if (!file->write(
            impl_->pcd_header.data(), impl_->pcd_header.size())) {
      return RuntimeOutputStatus::kPcdWriteFailed;
    }
    std::array<float, kPcdFieldsPerPoint * kPcdChunkPoints> packed{};
    for (std::size_t first = 0;
         first < impl_->pcd_points.size();
         first += kPcdChunkPoints) {
      const std::size_t count =
          packPcdChunk(impl_->pcd_points, first, packed);
      if (!file->write(
              packed.data(),
              count * kPcdFieldsPerPoint * sizeof(float))) {
        return RuntimeOutputStatus::kPcdWriteFailed;
      }
    }
    if (!file->flush()) {
      return RuntimeOutputStatus::kPcdWriteFailed;
    }

    impl_->pcd_points.clear();
    impl_->pcd_frames = 0;
    ++impl_->pcd_segment_index;
    ++impl_->pcd_written_segments;
    return RuntimeOutputStatus::kSuccess;
  } catch (...) {
    return RuntimeOutputStatus::kPcdWriteFailed;
  }
}

}  // namespace ros2
}  // namespace fast_lio
