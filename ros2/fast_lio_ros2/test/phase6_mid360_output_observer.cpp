#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

namespace {

using namespace std::chrono_literals;

/**
 * Test-only observer for installed-node public ROS output.
 *
 * It subscribes only to the frozen Odometry and two selected PointCloud2
 * topics, retains at most 900 fixed odometry values, and writes evidence after
 * shutdown. It does not call core/adapter internals, publish input, infer
 * missing messages, or contribute to the measured fastlio_mapping process.
 */

constexpr std::size_t kMaximumOdometry = 900U;

/** Paths owned by one observer process. */
struct Options {
  std::filesystem::path output_directory;
  std::filesystem::path ready_file;
};

/** Fixed public value copied from one Odometry message. */
struct OdometryRecord {
  std::int32_t stamp_seconds = 0;
  std::uint32_t stamp_nanoseconds = 0;
  std::array<double, 3> position{};
  std::array<double, 4> orientation{};
  std::array<double, 36> covariance{};
};

/** Aggregate public point-cloud observations without retained payload. */
struct CloudCounters {
  std::uint64_t messages = 0;
  std::uint64_t points = 0;
  std::uint64_t invalid_messages = 0;
  std::uint64_t nonfinite_points = 0;
  std::size_t maximum_points = 0;
};

// Rejects missing or unknown application arguments after ROS arguments leave.
Options parseOptions(const std::vector<std::string>& arguments) {
  Options options;
  for (std::size_t index = 1U; index < arguments.size(); ++index) {
    if (index + 1U >= arguments.size()) {
      throw std::runtime_error("phase-six observer option has no value");
    }
    const std::string& name = arguments[index];
    const std::string& value = arguments[++index];
    if (name == "--output-directory") {
      options.output_directory = value;
    } else if (name == "--ready-file") {
      options.ready_file = value;
    } else {
      throw std::runtime_error("unknown phase-six observer option");
    }
  }
  if (options.output_directory.empty() || options.ready_file.empty()) {
    throw std::runtime_error("phase-six observer paths are required");
  }
  return options;
}

// Writes one numeric std::array without an intermediate dynamic value.
template <std::size_t Size>
void writeArray(
    std::ostream& output,
    const std::array<double, Size>& values) {
  output << '[';
  for (std::size_t index = 0U; index < Size; ++index) {
    if (index != 0U) {
      output << ',';
    }
    output << values[index];
  }
  output << ']';
}

// Resolves the serialized x/y/z/intensity FLOAT32 offsets by public field name.
bool cloudFieldOffsets(
    const sensor_msgs::msg::PointCloud2& message,
    std::array<std::uint32_t, 4>& offsets) {
  constexpr std::array<const char*, 4> kNames{
      "x", "y", "z", "intensity"};
  for (std::size_t index = 0U; index < kNames.size(); ++index) {
    const auto field = std::find_if(
        message.fields.begin(),
        message.fields.end(),
        [name = kNames[index]](const sensor_msgs::msg::PointField& candidate) {
          return candidate.name == name;
        });
    if (field == message.fields.end() ||
        field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
        field->count != 1U ||
        field->offset + sizeof(float) > message.point_step) {
      return false;
    }
    offsets[index] = field->offset;
  }
  return true;
}

/** ROS graph observer with single-threaded callbacks. */
class OutputObserverNode final : public rclcpp::Node {
 public:
  // Creates all public output subscriptions and pre-reserves frozen capacity.
  explicit OutputObserverNode(Options options)
      : rclcpp::Node("phase6_mid360_output_observer"),
        options_(std::move(options)) {
    odometry_records_.reserve(kMaximumOdometry);
    odometry_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
        "/Odometry", rclcpp::QoS(rclcpp::KeepLast(1000)).reliable(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {
          consumeOdometry(*message);
        });
    registered_subscription_ =
        create_subscription<sensor_msgs::msg::PointCloud2>(
            "/cloud_registered",
            rclcpp::QoS(rclcpp::KeepLast(1000)).best_effort(),
            [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {
              consumeCloud(*message, registered_);
            });
    body_subscription_ =
        create_subscription<sensor_msgs::msg::PointCloud2>(
            "/cloud_registered_body",
            rclcpp::QoS(rclcpp::KeepLast(1000)).best_effort(),
            [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {
              consumeCloud(*message, body_);
            });
  }

  // Waits until all three installed-node publishers are DDS-discovered.
  void waitForPublishers() {
    const auto deadline = std::chrono::steady_clock::now() + 15s;
    while (odometry_subscription_->get_publisher_count() == 0U ||
           registered_subscription_->get_publisher_count() == 0U ||
           body_subscription_->get_publisher_count() == 0U) {
      if (std::chrono::steady_clock::now() >= deadline) {
        throw std::runtime_error(
            "phase-six observer did not discover installed publishers");
      }
      rclcpp::spin_some(shared_from_this());
      std::this_thread::sleep_for(20ms);
    }
  }

  // Creates the readiness marker only after DDS discovery is complete.
  void writeReadyFile() const {
    std::ofstream output(options_.ready_file);
    if (!output) {
      throw std::runtime_error("phase-six observer ready file could not open");
    }
    output << "ready\n";
  }

  // Writes bounded public output evidence after spinning has stopped.
  void writeEvidence() const {
    writeOdometry();
    writeSummary();
  }

 private:
  // Copies exact public trajectory and current-covariance fields.
  void consumeOdometry(const nav_msgs::msg::Odometry& message) {
    if (odometry_records_.size() == kMaximumOdometry) {
      odometry_capacity_exceeded_ = true;
      return;
    }
    const std::uint64_t receive_ns = static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
    if (odometry_records_.empty()) {
      first_odometry_receive_ns_ = receive_ns;
    }
    last_odometry_receive_ns_ = receive_ns;
    OdometryRecord record;
    record.stamp_seconds = message.header.stamp.sec;
    record.stamp_nanoseconds = message.header.stamp.nanosec;
    record.position = {
        message.pose.pose.position.x,
        message.pose.pose.position.y,
        message.pose.pose.position.z};
    record.orientation = {
        message.pose.pose.orientation.x,
        message.pose.pose.orientation.y,
        message.pose.pose.orientation.z,
        message.pose.pose.orientation.w};
    record.covariance = message.pose.covariance;
    odometry_records_.push_back(record);
  }

  // Counts and validates every serialized x/y/z/intensity cloud point.
  void consumeCloud(
      const sensor_msgs::msg::PointCloud2& message,
      CloudCounters& counters) noexcept {
    ++counters.messages;
    const std::uint64_t point_count =
        static_cast<std::uint64_t>(message.width) * message.height;
    counters.points += point_count;
    counters.maximum_points = std::max(
        counters.maximum_points, static_cast<std::size_t>(point_count));
    std::array<std::uint32_t, 4> field_offsets{};
    if (message.is_bigendian ||
        !cloudFieldOffsets(message, field_offsets) ||
        message.row_step != message.width * message.point_step ||
        message.data.size() !=
            static_cast<std::size_t>(message.row_step) * message.height) {
      ++counters.invalid_messages;
      return;
    }
    for (std::uint64_t index = 0U; index < point_count; ++index) {
      const std::uint8_t* source =
          message.data.data() + index * message.point_step;
      std::array<float, 4> values{};
      for (std::size_t field = 0U; field < values.size(); ++field) {
        std::memcpy(
            &values[field], source + field_offsets[field], sizeof(float));
      }
      if (!std::all_of(values.begin(), values.end(),
                       [](float value) { return std::isfinite(value); })) {
        ++counters.nonfinite_points;
      }
    }
  }

  // Writes exact Odometry values as one stable JSON object per line.
  void writeOdometry() const {
    std::ofstream output(options_.output_directory / "odometry.jsonl");
    if (!output) {
      throw std::runtime_error("phase-six odometry file could not open");
    }
    output << std::setprecision(17);
    for (std::size_t index = 0U; index < odometry_records_.size(); ++index) {
      const OdometryRecord& record = odometry_records_[index];
      output << "{\"index\":" << index
             << ",\"stamp_seconds\":" << record.stamp_seconds
             << ",\"stamp_nanoseconds\":" << record.stamp_nanoseconds
             << ",\"position\":";
      writeArray(output, record.position);
      output << ",\"orientation\":";
      writeArray(output, record.orientation);
      output << ",\"covariance\":";
      writeArray(output, record.covariance);
      output << "}\n";
    }
  }

  // Writes counts, point totals, and validation failures in one JSON object.
  void writeSummary() const {
    std::ofstream output(options_.output_directory / "observer_summary.json");
    if (!output) {
      throw std::runtime_error("phase-six observer summary could not open");
    }
    output << "{\n  \"odometry_count\": " << odometry_records_.size()
           << ",\n  \"odometry_capacity_exceeded\": "
           << (odometry_capacity_exceeded_ ? "true" : "false")
           << ",\n  \"first_odometry_receive_monotonic_ns\": "
           << first_odometry_receive_ns_
           << ",\n  \"last_odometry_receive_monotonic_ns\": "
           << last_odometry_receive_ns_
           << ",\n  \"registered_cloud_count\": "
           << registered_.messages
           << ",\n  \"registered_cloud_points\": "
           << registered_.points
           << ",\n  \"registered_cloud_maximum_points\": "
           << registered_.maximum_points
           << ",\n  \"registered_cloud_invalid_messages\": "
           << registered_.invalid_messages
           << ",\n  \"registered_cloud_nonfinite_points\": "
           << registered_.nonfinite_points
           << ",\n  \"body_cloud_count\": " << body_.messages
           << ",\n  \"body_cloud_points\": " << body_.points
           << ",\n  \"body_cloud_maximum_points\": "
           << body_.maximum_points
           << ",\n  \"body_cloud_invalid_messages\": "
           << body_.invalid_messages
           << ",\n  \"body_cloud_nonfinite_points\": "
           << body_.nonfinite_points << "\n}\n";
  }

  Options options_;
  std::vector<OdometryRecord> odometry_records_;
  CloudCounters registered_;
  CloudCounters body_;
  bool odometry_capacity_exceeded_ = false;
  std::uint64_t first_odometry_receive_ns_ = 0U;
  std::uint64_t last_odometry_receive_ns_ = 0U;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr
      odometry_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr
      registered_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr
      body_subscription_;
};

}  // namespace

// Observes until SIGINT and writes evidence after the executor stops.
int main(int argc, char** argv) {
  try {
    rclcpp::init(argc, argv);
    const Options options = parseOptions(rclcpp::remove_ros_arguments(
        argc, const_cast<const char* const*>(argv)));
    auto observer = std::make_shared<OutputObserverNode>(options);
    observer->waitForPublishers();
    observer->writeReadyFile();
    rclcpp::spin(observer);
    observer->writeEvidence();
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "phase6_mid360_output_observer: " << error.what() << '\n';
    return 1;
  }
}
