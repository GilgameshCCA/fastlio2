#include "fast_lio/core/mid360_preprocessor.hpp"

#include "fast_lio_config_validation.hpp"

#include <cmath>
#include <stdexcept>

namespace fast_lio {
namespace core {
namespace {

constexpr std::size_t kGroupSize = 8;
constexpr double kDistanceA = 0.01;
constexpr double kDistanceB = 0.1;
constexpr double kInfiniteRange = 10;
constexpr double kMaxMidRatio = 6.25;
constexpr double kMidMinRatio = 6.25;
constexpr double kPointToLineRatio = 225;
constexpr double kEdgeA = 2;
constexpr double kEdgeB = 0.1;
constexpr double kSmallPlaneRatio = 1.2;
constexpr double kDuplicateEpsilon = 1e-7;
constexpr double kPi = 3.14159265358979323846;

double cosineDegrees(double degrees) {
  return std::cos(degrees / 180.0 * kPi);
}

const double kCosine170Degrees = cosineDegrees(170.0);
const double kCosine8Degrees = cosineDegrees(8.0);
const double kCosine160Degrees = cosineDegrees(160.0);
const double kCosine172Point5Degrees = cosineDegrees(172.5);

}  // namespace

namespace detail {

// Rejects invalid Mid-360 preprocessing values.
void validateMid360PreprocessorConfig(
    const Mid360PreprocessorConfig& config) {
  if (config.scan_lines < 1 || config.scan_lines > 128) {
    throw std::invalid_argument("scan_lines must be between 1 and 128");
  }
  if (!std::isfinite(config.blind) || config.blind < 0) {
    throw std::invalid_argument("blind must be finite and non-negative");
  }
  if (config.point_filter_num < 1) {
    throw std::invalid_argument("point_filter_num must be at least 1");
  }
}

}  // namespace detail

Mid360Preprocessor::Mid360Preprocessor(Mid360PreprocessorConfig config)
    : config_(config) {
  detail::validateMid360PreprocessorConfig(config_);

  scan_points_.resize(static_cast<std::size_t>(config_.scan_lines));
  point_types_.resize(static_cast<std::size_t>(config_.scan_lines));
}

bool Mid360Preprocessor::hasValidTag(std::uint8_t tag) {
  const std::uint8_t masked = tag & 0x30;
  return masked == 0x00 || masked == 0x10;
}

bool Mid360Preprocessor::differs(
    const PointType& lhs, const PointType& rhs) {
  return std::abs(lhs.x - rhs.x) > kDuplicateEpsilon ||
      std::abs(lhs.y - rhs.y) > kDuplicateEpsilon ||
      std::abs(lhs.z - rhs.z) > kDuplicateEpsilon;
}

Mid360Preprocessor::PointType Mid360Preprocessor::convertPoint(
    const Mid360Point& input) {
  PointType output{};
  output.x = input.x;
  output.y = input.y;
  output.z = input.z;
  output.intensity = input.reflectivity;
  output.normal_x = 0;
  output.normal_y = 0;
  output.normal_z = 0;
  output.curvature = input.offset_time / 1000000.0f;
  return output;
}

void Mid360Preprocessor::process(
    const Mid360Frame& frame, PointCloud& output) {
  output.clear();
  output.reserve(frame.points.size());

  plane_judge_calls_ = 0;
  end_extension_calls_ = 0;
  blind_neighbor_skips_ = 0;
  all_blind_returns_ = 0;

  full_points_.clear();
  full_points_.resize(frame.points.size());
  for (PointCloud& scan : scan_points_) {
    scan.clear();
  }
  for (std::vector<PointInfo>& types : point_types_) {
    types.clear();
  }

  if (config_.feature_enabled) {
    processFeatures(frame, output);
  } else {
    processDefault(frame, output);
  }

  output.width = static_cast<std::uint32_t>(output.points.size());
  output.height = 1;
  output.is_dense = true;
}

void Mid360Preprocessor::processDefault(
    const Mid360Frame& frame, PointCloud& output) {
  std::size_t valid_points = 0;
  const double blind_squared = config_.blind * config_.blind;

  for (std::size_t index = 1; index < frame.points.size(); ++index) {
    const Mid360Point& input = frame.points[index];
    if (input.line >= config_.scan_lines || !hasValidTag(input.tag)) {
      continue;
    }

    ++valid_points;
    if (valid_points % static_cast<std::size_t>(config_.point_filter_num) !=
        0) {
      continue;
    }

    full_points_[index] = convertPoint(input);
    const PointType& point = full_points_[index];
    const float range_squared =
        point.x * point.x + point.y * point.y + point.z * point.z;
    if (differs(point, full_points_[index - 1]) &&
        range_squared > blind_squared) {
      output.push_back(point);
    }
  }
}

void Mid360Preprocessor::processFeatures(
    const Mid360Frame& frame, PointCloud& output) {
  for (std::size_t index = 1; index < frame.points.size(); ++index) {
    const Mid360Point& input = frame.points[index];
    if (input.line >= config_.scan_lines || !hasValidTag(input.tag)) {
      continue;
    }

    full_points_[index] = convertPoint(input);
    if (differs(full_points_[index], full_points_[index - 1])) {
      scan_points_[input.line].push_back(full_points_[index]);
    }
  }

  for (std::size_t line = 0; line < scan_points_.size(); ++line) {
    PointCloud& points = scan_points_[line];
    if (points.size() <= 5) {
      continue;
    }

    std::vector<PointInfo>& types = point_types_[line];
    types.resize(points.size());
    for (std::size_t index = 0; index + 1 < points.size(); ++index) {
      types[index].range = std::sqrt(
          points[index].x * points[index].x +
          points[index].y * points[index].y);
      const double vx = points[index].x - points[index + 1].x;
      const double vy = points[index].y - points[index + 1].y;
      const double vz = points[index].z - points[index + 1].z;
      types[index].distance =
          std::sqrt(vx * vx + vy * vy + vz * vz);
    }
    const std::size_t last = points.size() - 1;
    types[last].range = std::sqrt(
        points[last].x * points[last].x +
        points[last].y * points[last].y);
    giveFeatures(points, types, output);
  }
}

void Mid360Preprocessor::giveFeatures(
    const PointCloud& points,
    std::vector<PointInfo>& types,
    PointCloud& output) {
  if (points.empty()) {
    return;
  }

  std::size_t head = 0;
  while (head < types.size() && types[head].range < config_.blind) {
    ++head;
  }
  if (head == types.size()) {
    ++all_blind_returns_;
    return;
  }

  const std::size_t plane_limit =
      points.size() > kGroupSize ? points.size() - kGroupSize : 0;
  Eigen::Vector3d current_direction = Eigen::Vector3d::Zero();
  Eigen::Vector3d last_direction = Eigen::Vector3d::Zero();
  std::size_t next = 0;
  int last_state = 0;

  for (std::size_t index = head; index < plane_limit; ++index) {
    if (types[index].range < config_.blind) {
      continue;
    }

    const int plane_type =
        planeJudge(points, types, index, next, current_direction);
    if (plane_type == 1) {
      for (std::size_t mark = index; mark <= next; ++mark) {
        types[mark].feature =
            mark != index && mark != next ? kRealPlane : kPossiblePlane;
      }

      if (last_state == 1 && last_direction.norm() > 0.1) {
        const double direction_dot =
            last_direction.transpose() * current_direction;
        types[index].feature =
            direction_dot > -0.707 && direction_dot < 0.707
            ? kEdgePlane
            : kRealPlane;
      }

      index = next - 1;
      last_state = 1;
    } else {
      index = next;
      last_state = 0;
    }
    last_direction = current_direction;
  }

  const std::size_t edge_limit =
      points.size() > 3 ? points.size() - 3 : 0;
  for (std::size_t index = head + 3; index < edge_limit; ++index) {
    if (types[index].range < config_.blind ||
        types[index].feature >= kRealPlane) {
      continue;
    }
    if (types[index - 1].distance < 1e-16 ||
        types[index].distance < 1e-16) {
      continue;
    }

    const Eigen::Vector3d point_vector(
        points[index].x, points[index].y, points[index].z);
    const double point_norm = point_vector.norm();
    if (point_norm == 0) {
      continue;
    }
    Eigen::Vector3d neighbor_vectors[2] = {
        Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
    bool neighbor_is_valid[2] = {false, false};

    for (int neighbor = 0; neighbor < 2; ++neighbor) {
      const std::size_t neighbor_index =
          neighbor == kPrevious ? index - 1 : index + 1;
      if (types[neighbor_index].range < config_.blind) {
        ++blind_neighbor_skips_;
        types[index].edge_jump[neighbor] =
            types[index].range > kInfiniteRange
            ? kNeighborInfinite
            : kNeighborBlind;
        continue;
      }

      neighbor_vectors[neighbor] = Eigen::Vector3d(
          points[neighbor_index].x,
          points[neighbor_index].y,
          points[neighbor_index].z);
      neighbor_vectors[neighbor] -= point_vector;
      const double neighbor_norm =
          neighbor_vectors[neighbor].norm();
      if (neighbor_norm == 0) {
        continue;
      }
      neighbor_is_valid[neighbor] = true;

      types[index].angle[neighbor] =
          point_vector.dot(neighbor_vectors[neighbor]) /
          point_norm / neighbor_norm;
      if (types[index].angle[neighbor] < kCosine170Degrees) {
        types[index].edge_jump[neighbor] = kNeighbor180;
      } else if (
          types[index].angle[neighbor] > kCosine8Degrees) {
        types[index].edge_jump[neighbor] = kNeighborZero;
      }
    }

    if (neighbor_is_valid[kPrevious] && neighbor_is_valid[kNext]) {
      types[index].intersect =
          neighbor_vectors[kPrevious].dot(neighbor_vectors[kNext]) /
          neighbor_vectors[kPrevious].norm() /
          neighbor_vectors[kNext].norm();
    }

    if (types[index].edge_jump[kPrevious] == kNeighborNormal &&
        types[index].edge_jump[kNext] == kNeighborZero &&
        types[index].distance > 0.0225 &&
        types[index].distance >
            4 * types[index - 1].distance) {
      if (types[index].intersect > kCosine160Degrees &&
          edgeJumpJudge(points, types, index, kPrevious)) {
        types[index].feature = kEdgeJump;
      }
    } else if (
        types[index].edge_jump[kPrevious] == kNeighborZero &&
        types[index].edge_jump[kNext] == kNeighborNormal &&
        types[index - 1].distance > 0.0225 &&
        types[index - 1].distance >
            4 * types[index].distance) {
      if (types[index].intersect > kCosine160Degrees &&
          edgeJumpJudge(points, types, index, kNext)) {
        types[index].feature = kEdgeJump;
      }
    } else if (
        types[index].edge_jump[kPrevious] == kNeighborNormal &&
        types[index].edge_jump[kNext] == kNeighborInfinite) {
      if (edgeJumpJudge(points, types, index, kPrevious)) {
        types[index].feature = kEdgeJump;
      }
    } else if (
        types[index].edge_jump[kPrevious] == kNeighborInfinite &&
        types[index].edge_jump[kNext] == kNeighborNormal) {
      if (edgeJumpJudge(points, types, index, kNext)) {
        types[index].feature = kEdgeJump;
      }
    } else if (
        types[index].edge_jump[kPrevious] > kNeighborNormal &&
        types[index].edge_jump[kNext] > kNeighborNormal &&
        types[index].feature == kNormal) {
      types[index].feature = kWire;
    }
  }

  const std::size_t small_plane_limit = points.size() - 1;
  for (std::size_t index = head + 1;
       index < small_plane_limit;
       ++index) {
    if (types[index].range < config_.blind ||
        types[index - 1].range < config_.blind ||
        types[index + 1].range < config_.blind) {
      continue;
    }
    if (types[index - 1].distance < 1e-8 ||
        types[index].distance < 1e-8) {
      continue;
    }
    if (types[index].feature != kNormal) {
      continue;
    }

    const double ratio =
        types[index - 1].distance >
            types[index].distance
        ? types[index - 1].distance /
            types[index].distance
        : types[index].distance /
            types[index - 1].distance;
    if (types[index].intersect < kCosine172Point5Degrees &&
        ratio < kSmallPlaneRatio) {
      if (types[index - 1].feature == kNormal) {
        types[index - 1].feature = kRealPlane;
      }
      if (types[index + 1].feature == kNormal) {
        types[index + 1].feature = kRealPlane;
      }
      types[index].feature = kRealPlane;
    }
  }

  std::ptrdiff_t last_surface = -1;
  for (std::size_t index = head; index < points.size(); ++index) {
    if (types[index].feature == kPossiblePlane ||
        types[index].feature == kRealPlane) {
      if (last_surface == -1) {
        last_surface = static_cast<std::ptrdiff_t>(index);
      }

      if (index == static_cast<std::size_t>(
              last_surface + config_.point_filter_num - 1)) {
        PointType point{};
        point.x = points[index].x;
        point.y = points[index].y;
        point.z = points[index].z;
        point.intensity = points[index].intensity;
        point.normal_x = 0;
        point.normal_y = 0;
        point.normal_z = 0;
        point.curvature = points[index].curvature;
        output.push_back(point);
        last_surface = -1;
      }
      continue;
    }

    if (last_surface != -1) {
      PointType average{};
      for (std::size_t point_index =
               static_cast<std::size_t>(last_surface);
           point_index < index;
           ++point_index) {
        average.x += points[point_index].x;
        average.y += points[point_index].y;
        average.z += points[point_index].z;
        average.intensity += points[point_index].intensity;
        average.curvature += points[point_index].curvature;
      }
      const float count =
          static_cast<float>(index -
              static_cast<std::size_t>(last_surface));
      average.x /= count;
      average.y /= count;
      average.z /= count;
      average.intensity /= count;
      average.normal_x = 0;
      average.normal_y = 0;
      average.normal_z = 0;
      average.curvature /= count;
      output.push_back(average);
    }
    last_surface = -1;
  }
}

int Mid360Preprocessor::planeJudge(
    const PointCloud& points,
    std::vector<PointInfo>& types,
    std::size_t current,
    std::size_t& next,
    Eigen::Vector3d& direction) {
  ++plane_judge_calls_;
  double group_distance =
      kDistanceA * types[current].range + kDistanceB;
  group_distance *= group_distance;

  double two_distance = 0;
  std::vector<double> distances;
  distances.reserve(20);

  for (next = current; next < current + kGroupSize; ++next) {
    if (next >= points.size() || types[next].range < config_.blind) {
      direction.setZero();
      return 2;
    }
    distances.push_back(types[next].distance);
  }

  double vx = 0;
  double vy = 0;
  double vz = 0;
  for (;;) {
    if (current >= points.size() || next >= points.size()) {
      break;
    }
    if (types[next].range < config_.blind) {
      direction.setZero();
      return 2;
    }

    vx = points[next].x - points[current].x;
    vy = points[next].y - points[current].y;
    vz = points[next].z - points[current].z;
    two_distance = vx * vx + vy * vy + vz * vz;
    if (two_distance >= group_distance) {
      break;
    }
    distances.push_back(types[next].distance);
    ++next;
  }

  if (next >= points.size()) {
    ++end_extension_calls_;
    next = points.size() - 1;
  }

  double length_width = 0;
  double first_vector[3] = {0, 0, 0};
  double cross_product[3] = {0, 0, 0};
  for (std::size_t index = current + 1; index < next; ++index) {
    if (index >= points.size() || current >= points.size()) {
      break;
    }
    first_vector[0] = points[index].x - points[current].x;
    first_vector[1] = points[index].y - points[current].y;
    first_vector[2] = points[index].z - points[current].z;

    cross_product[0] = first_vector[1] * vz - vy * first_vector[2];
    cross_product[1] = first_vector[2] * vx - first_vector[0] * vz;
    cross_product[2] = first_vector[0] * vy - vx * first_vector[1];
    const double width =
        cross_product[0] * cross_product[0] +
        cross_product[1] * cross_product[1] +
        cross_product[2] * cross_product[2];
    if (width > length_width) {
      length_width = width;
    }
  }

  if (two_distance == 0 ||
      (length_width > 0 &&
       two_distance * two_distance / length_width < kPointToLineRatio)) {
    direction.setZero();
    return 0;
  }

  for (std::size_t left = 0; left + 1 < distances.size(); ++left) {
    for (std::size_t right = left + 1;
         right < distances.size();
         ++right) {
      if (distances[left] < distances[right]) {
        const double temporary = distances[left];
        distances[left] = distances[right];
        distances[right] = temporary;
      }
    }
  }

  if (distances[distances.size() - 2] < 1e-16) {
    direction.setZero();
    return 0;
  }

  const double max_mid =
      distances[0] / distances[distances.size() / 2];
  const double mid_min =
      distances[distances.size() / 2] /
      distances[distances.size() - 2];
  if (max_mid >= kMaxMidRatio || mid_min >= kMidMinRatio) {
    direction.setZero();
    return 0;
  }

  direction << vx, vy, vz;
  direction.normalize();
  return 1;
}

bool Mid360Preprocessor::edgeJumpJudge(
    const PointCloud&,
    const std::vector<PointInfo>& types,
    std::size_t index,
    Surround direction) const {
  if (direction == kPrevious) {
    if (types[index - 1].range < config_.blind ||
        types[index - 2].range < config_.blind) {
      return false;
    }
  } else {
    if (types[index + 1].range < config_.blind ||
        types[index + 2].range < config_.blind) {
      return false;
    }
  }

  double first_distance =
      direction == kPrevious
      ? types[index - 1].distance
      : types[index].distance;
  double second_distance =
      direction == kPrevious
      ? types[index - 2].distance
      : types[index + 1].distance;
  if (first_distance < second_distance) {
    const double temporary = first_distance;
    first_distance = second_distance;
    second_distance = temporary;
  }

  first_distance = std::sqrt(first_distance);
  second_distance = std::sqrt(second_distance);
  return first_distance <= kEdgeA * second_distance &&
      first_distance - second_distance <= kEdgeB;
}

}  // namespace core
}  // namespace fast_lio
