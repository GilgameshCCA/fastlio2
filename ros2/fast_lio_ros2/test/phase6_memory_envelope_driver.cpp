#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

#include <time.h>

namespace {

using namespace std::chrono_literals;

constexpr double kMapMotionSpeedMetersPerSecond = 7.0;
constexpr double kWarmupMapMotionSpeedMetersPerSecond = 30.0;

/**
 * External synthetic-input driver for the installed-node memory envelope.
 *
 * The driver publishes only public ROS messages and writes external phase
 * markers to a caller-owned FIFO. It observes output counts but cannot call
 * node, adapter, core, map, allocator, or test-access internals. Example:
 * phase6_ros2_memory_driver --phase-fifo /tmp/phase.fifo --summary-json out.
 */

/** Fixed command-line values for one bounded driver run. */
struct DriverOptions {
  std::filesystem::path phase_fifo;
  std::filesystem::path summary_json;
  double setup_seconds = 5.0;
  double warmup_seconds = 60.0;
  double evaluation_seconds = 600.0;
  std::size_t warmup_rollbacks = 10U;
  std::size_t evaluation_rollbacks = 120U;
};

// Stops one driver run with a stable diagnostic.
void require(const bool condition, const char* message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

// Parses only the test-driver options and rejects an incomplete invocation.
DriverOptions parseOptions(const int argc, char** argv) {
  DriverOptions options;
  for (int index = 1; index < argc; ++index) {
    const std::string argument(argv[index]);
    require(index + 1 < argc, "phase-six driver option has no value");
    const std::string value(argv[++index]);
    if (argument == "--phase-fifo") {
      options.phase_fifo = value;
    } else if (argument == "--summary-json") {
      options.summary_json = value;
    } else if (argument == "--setup-seconds") {
      options.setup_seconds = std::stod(value);
    } else if (argument == "--warmup-seconds") {
      options.warmup_seconds = std::stod(value);
    } else if (argument == "--evaluation-seconds") {
      options.evaluation_seconds = std::stod(value);
    } else if (argument == "--warmup-rollbacks") {
      options.warmup_rollbacks = std::stoull(value);
    } else if (argument == "--evaluation-rollbacks") {
      options.evaluation_rollbacks = std::stoull(value);
    } else {
      throw std::runtime_error("unknown phase-six driver option");
    }
  }
  require(
      !options.phase_fifo.empty() && !options.summary_json.empty() &&
          options.setup_seconds >= 0.0 && options.warmup_seconds > 0.0 &&
          options.evaluation_seconds > 0.0,
      "phase-six driver options are invalid");
  return options;
}

// Returns CLOCK_MONOTONIC nanoseconds for the external phase protocol.
std::uint64_t monotonicNanoseconds() {
  timespec value{};
  require(::clock_gettime(CLOCK_MONOTONIC, &value) == 0,
          "phase-six driver could not read CLOCK_MONOTONIC");
  return static_cast<std::uint64_t>(value.tv_sec) * 1000000000ULL +
      static_cast<std::uint64_t>(value.tv_nsec);
}

// Converts one nonnegative synthetic timestamp to the ROS representation.
builtin_interfaces::msg::Time makeStamp(const double seconds) {
  builtin_interfaces::msg::Time stamp;
  const double integral = std::floor(seconds);
  stamp.sec = static_cast<std::int32_t>(integral);
  const std::int64_t nanoseconds =
      std::llround((seconds - integral) * 1.0e9);
  if (nanoseconds == 1000000000LL) {
    ++stamp.sec;
    stamp.nanosec = 0U;
  } else {
    stamp.nanosec = static_cast<std::uint32_t>(nanoseconds);
  }
  return stamp;
}

/** Public-graph publisher and bounded output observer. */
class EnvelopeDriverNode : public rclcpp::Node {
 public:
  // Creates input publishers; output subscribers remain disabled initially.
  EnvelopeDriverNode()
      : rclcpp::Node("phase6_memory_envelope_driver") {
    lidar_ = create_publisher<livox_ros_driver2::msg::CustomMsg>(
        "/livox/lidar", rclcpp::QoS(rclcpp::KeepLast(4)).reliable());
    imu_ = create_publisher<sensor_msgs::msg::Imu>(
        "/livox/imu", rclcpp::QoS(rclcpp::KeepLast(256)).reliable());
  }

  // Waits for both installed-node subscriptions with a bounded deadline.
  void waitForInstalledNode() {
    const auto deadline = std::chrono::steady_clock::now() + 15s;
    while (lidar_->get_subscription_count() == 0U ||
           imu_->get_subscription_count() == 0U) {
      require(std::chrono::steady_clock::now() < deadline,
              "installed-node input subscriptions were not discovered");
      rclcpp::spin_some(shared_from_this());
      std::this_thread::sleep_for(20ms);
    }
  }

  // Adds output subscriptions once to exercise enabled DDS output paths.
  void enableOutputObservation() {
    if (outputs_enabled_) {
      return;
    }
    outputs_enabled_ = true;
    odometry_ = create_subscription<nav_msgs::msg::Odometry>(
        "/Odometry", rclcpp::QoS(10).reliable(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {
          ++odometry_count_;
          const auto& position = message->pose.pose.position;
          maximum_odometry_displacement_ = std::max(
              maximum_odometry_displacement_,
              std::sqrt(
                  position.x * position.x +
                  position.y * position.y +
                  position.z * position.z));
        });
    path_ = create_subscription<nav_msgs::msg::Path>(
        "/path", rclcpp::QoS(1).reliable(),
        [this](nav_msgs::msg::Path::ConstSharedPtr message) {
          ++path_count_;
          maximum_path_poses_ = std::max(
              maximum_path_poses_, message->poses.size());
        });
    cloud_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/cloud_registered",
        rclcpp::QoS(rclcpp::KeepLast(1)).best_effort(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr) {
          ++cloud_count_;
        });
  }

  // Publishes one deterministic plane scan at the current sensor time.
  void publishLidar(const double translation) {
    livox_ros_driver2::msg::CustomMsg lidar;
    lidar.header.stamp = makeStamp(timestamp_seconds_);
    lidar.points.reserve(300U);
    for (int x = -5; x < 5; ++x) {
      for (int y = -5; y < 5; ++y) {
        const float first = static_cast<float>(x) * 0.25F;
        const float second = static_cast<float>(y) * 0.25F;

        livox_ros_driver2::msg::CustomPoint floor;
        floor.x = first +
            static_cast<float>(translation);
        floor.y = second;
        floor.z = 1.0F;
        floor.reflectivity = 30U;
        floor.tag = 0x10;
        lidar.points.push_back(floor);

        livox_ros_driver2::msg::CustomPoint x_wall;
        x_wall.x = 3.0F + static_cast<float>(translation);
        x_wall.y = first;
        x_wall.z = second + 3.0F;
        x_wall.reflectivity = 60U;
        x_wall.tag = 0x10;
        lidar.points.push_back(x_wall);

        livox_ros_driver2::msg::CustomPoint y_wall;
        y_wall.x = first + static_cast<float>(translation);
        y_wall.y = 3.0F;
        y_wall.z = second + 3.0F;
        y_wall.reflectivity = 90U;
        y_wall.tag = 0x10;
        lidar.points.push_back(y_wall);
      }
    }
    lidar.point_num = static_cast<std::uint32_t>(lidar.points.size());
    lidar_->publish(lidar);
    ++lidar_count_;
  }

  // Publishes one finite IMU sample and advances the 100 Hz sensor clock.
  void publishImu() {
    sensor_msgs::msg::Imu imu;
    imu.header.stamp = makeStamp(timestamp_seconds_);
    imu.linear_acceleration.z = 1.0;
    imu_->publish(imu);
    ++imu_count_;

    timestamp_seconds_ += 0.01;
  }

  // Moves the public input clock backwards to request one cold session switch.
  void rollBackInputClock() {
    timestamp_seconds_ = std::max(1.0, timestamp_seconds_ - 5.0);
    ++rollback_count_;
  }

  // Publishes one rejected adapter input without mutating the valid stream.
  void publishInvalidLidar() {
    livox_ros_driver2::msg::CustomMsg invalid;
    invalid.header.stamp = makeStamp(timestamp_seconds_);
    invalid.point_num = 1U;
    lidar_->publish(invalid);
    ++invalid_lidar_count_;
  }

  // Services output callbacks without creating a second executor thread.
  void spinAvailable() {
    rclcpp::spin_some(shared_from_this());
  }

  // Writes the bounded driver/output counters as one JSON object.
  void writeSummary(const std::filesystem::path& path) const {
    std::ofstream output(path);
    require(static_cast<bool>(output),
            "phase-six driver summary could not be opened");
    output << "{\n"
           << "  \"lidar_published\": " << lidar_count_ << ",\n"
           << "  \"imu_published\": " << imu_count_ << ",\n"
           << "  \"rollbacks\": " << rollback_count_ << ",\n"
           << "  \"invalid_lidar_published\": " << invalid_lidar_count_ << ",\n"
           << "  \"odometry_received\": " << odometry_count_ << ",\n"
           << "  \"path_received\": " << path_count_ << ",\n"
           << "  \"cloud_received\": " << cloud_count_ << ",\n"
           << "  \"maximum_path_poses\": " << maximum_path_poses_ << ",\n"
           << "  \"maximum_odometry_displacement\": "
           << maximum_odometry_displacement_ << "\n"
           << "}\n";
  }

 private:
  rclcpp::Publisher<livox_ros_driver2::msg::CustomMsg>::SharedPtr lidar_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_;
  bool outputs_enabled_ = false;
  double timestamp_seconds_ = 1000.0;
  std::size_t lidar_count_ = 0U;
  std::size_t imu_count_ = 0U;
  std::size_t rollback_count_ = 0U;
  std::size_t invalid_lidar_count_ = 0U;
  std::size_t odometry_count_ = 0U;
  std::size_t path_count_ = 0U;
  std::size_t cloud_count_ = 0U;
  std::size_t maximum_path_poses_ = 0U;
  double maximum_odometry_displacement_ = 0.0;
};

// Writes one ordered external phase marker and flushes it immediately.
void writePhase(std::ofstream& fifo, const char* phase) {
  fifo << monotonicNanoseconds() << '\t' << phase << '\n';
  fifo.flush();
  require(static_cast<bool>(fifo), "phase-six driver phase write failed");
}

// Waits one bounded no-input interval while servicing graph callbacks.
void runNoInput(
    const std::shared_ptr<EnvelopeDriverNode>& node,
    const double duration_seconds) {
  const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(duration_seconds);
  while (std::chrono::steady_clock::now() < deadline) {
    node->spinAvailable();
    std::this_thread::sleep_for(20ms);
  }
}

// Returns the next stationary evaluation or deletion-preserving warmup reset.
double rollbackFraction(
    const bool evaluation,
    const std::size_t completed_rollbacks,
    const std::size_t requested_rollbacks) {
  if (requested_rollbacks <= 1U) {
    return evaluation ? 0.0 : 0.90;
  }
  if (evaluation) {
    if (requested_rollbacks != 120U) {
      return 0.95 * static_cast<double>(completed_rollbacks) /
          static_cast<double>(requested_rollbacks - 1U);
    }
    const std::size_t pair_index = completed_rollbacks / 2U;
    const double within_pair = completed_rollbacks % 2U == 0U
        ? 0.0
        : 0.45;
    return (static_cast<double>(pair_index) + within_pair) / 60.0;
  }
  if (completed_rollbacks == 0U) {
    return 0.60;
  }
  if (completed_rollbacks + 1U >= requested_rollbacks) {
    return 0.99;
  }
  const double remaining_progress = static_cast<double>(
      completed_rollbacks - 1U) /
      static_cast<double>(requested_rollbacks - 2U);
  return 0.72 + (0.99 - 0.72) * remaining_progress;
}

// Publishes one prewarmed input phase and returns its final map translation.
double runInput(
    const std::shared_ptr<EnvelopeDriverNode>& node,
    const double duration_seconds,
    const double initial_translation,
    const bool evaluation,
    const std::size_t requested_rollbacks) {
  const auto origin = std::chrono::steady_clock::now();
  auto next_frame = origin;
  std::size_t completed_rollbacks = 0U;
  std::size_t tick = 0U;
  // Prewarm map movement through deletion, then use six replacements in every
  // measured window so allocator residency remains stationary.
  const double motion_speed = evaluation
      ? kMapMotionSpeedMetersPerSecond
      : kWarmupMapMotionSpeedMetersPerSecond;
  const double motion_duration =
      evaluation ? 0.0 : duration_seconds;
  while (std::chrono::duration<double>(
             std::chrono::steady_clock::now() - origin).count() <
         duration_seconds) {
    const double elapsed = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - origin).count();
    const double fraction = duration_seconds == 0.0
        ? 0.0
        : elapsed / duration_seconds;
    if (fraction >= 0.2) {
      node->enableOutputObservation();
    }
    const double motion_seconds = std::clamp(
        elapsed,
        0.0,
        motion_duration);
    const double translation = initial_translation +
        motion_seconds * motion_speed;
    const bool lidar_tick = tick % 10U == 0U;
    const double next_rollback_fraction = rollbackFraction(
        evaluation, completed_rollbacks, requested_rollbacks);
    if (completed_rollbacks < requested_rollbacks &&
        fraction >= next_rollback_fraction && lidar_tick) {
      node->rollBackInputClock();
      ++completed_rollbacks;
    }
    if (lidar_tick) {
      node->publishLidar(translation);
    }
    node->publishImu();
    node->spinAvailable();
    ++tick;
    next_frame += 10ms;
    std::this_thread::sleep_until(next_frame);
  }
  node->spinAvailable();
  require(completed_rollbacks == requested_rollbacks,
          "phase-six driver did not complete requested rollbacks");
  return initial_translation +
      motion_duration * motion_speed;
}

// Runs the complete external driver protocol and returns a process status.
int runDriver(const DriverOptions& options) {
  auto node = std::make_shared<EnvelopeDriverNode>();
  node->waitForInstalledNode();
  std::ofstream phases(options.phase_fifo);
  require(static_cast<bool>(phases), "phase-six driver FIFO could not be opened");

  writePhase(phases, "setup");
  runNoInput(node, options.setup_seconds);
  writePhase(phases, "warmup");
  const double warmup_translation = runInput(
      node,
      options.warmup_seconds,
      0.0,
      false,
      options.warmup_rollbacks);
  writePhase(phases, "evaluate");
  runInput(
      node,
      options.evaluation_seconds,
      warmup_translation,
      true,
      options.evaluation_rollbacks);
  writePhase(phases, "fault");
  node->publishInvalidLidar();
  runNoInput(node, 1.0);
  writePhase(phases, "stop");
  node->writeSummary(options.summary_json);
  return 0;
}

}  // namespace

// Initializes only the external driver graph and reports bounded failures.
int main(int argc, char** argv) {
  try {
    const DriverOptions options = parseOptions(argc, argv);
    rclcpp::init(argc, argv);
    const int result = runDriver(options);
    rclcpp::shutdown();
    return result;
  } catch (const std::exception& error) {
    std::cerr << "phase6_ros2_memory_driver: " << error.what() << '\n';
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 1;
  }
}
