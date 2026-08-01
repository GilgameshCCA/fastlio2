#include "runtime_output_internal.hpp"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <ios>
#include <memory>
#include <string>
#include <utility>

namespace fast_lio {
namespace ros2 {
namespace {

/** Native checked std::ofstream owned by one serial RuntimeOutput. */
class NativeRuntimeFile final : public RuntimeFile {
 public:
  // Opens one truncating text or binary stream.
  NativeRuntimeFile(
      const std::filesystem::path& path,
      RuntimeFileMode mode)
      : stream_(
            path,
            std::ios::out | std::ios::trunc |
                (mode == RuntimeFileMode::kBinary
                     ? std::ios::binary
                     : std::ios::openmode{})) {}

  // Returns whether construction opened a usable stream.
  bool isOpen() const noexcept {
    return stream_.is_open() && stream_.good();
  }

  // Writes exactly one byte range without throwing across the boundary.
  bool write(const void* data, std::size_t size) noexcept override {
    try {
      stream_.write(static_cast<const char*>(data),
                    static_cast<std::streamsize>(size));
      return stream_.good();
    } catch (...) {
      return false;
    }
  }

  // Flushes the stream and reports delayed write failures.
  bool flush() noexcept override {
    try {
      stream_.flush();
      return stream_.good();
    } catch (...) {
      return false;
    }
  }

 private:
  std::ofstream stream_;
};

/** Production factory with no retries or implicit directory mutation. */
class NativeRuntimeFileFactory final : public RuntimeFileFactory {
 public:
  // Opens/truncates one native stream or returns null on any failure.
  std::unique_ptr<RuntimeFile> open(
      const std::filesystem::path& path,
      RuntimeFileMode mode) noexcept override {
    try {
      auto file = std::make_unique<NativeRuntimeFile>(path, mode);
      if (!file->isOpen()) {
        return nullptr;
      }
      return file;
    } catch (...) {
      return nullptr;
    }
  }
};

// Writes one prepared row once and commits its counter only after success.
RuntimeOutputStatus writePreparedRow(
    RuntimeFile& file,
    const std::string& row,
    bool& written,
    std::uint64_t& count) noexcept {
  if (written) {
    return RuntimeOutputStatus::kInvalidResult;
  }
  if (!file.write(row.data(), row.size())) {
    return RuntimeOutputStatus::kFileWriteFailed;
  }
  written = true;
  ++count;
  return RuntimeOutputStatus::kSuccess;
}

}  // namespace

// Returns the production truncating std::ofstream file boundary.
std::shared_ptr<RuntimeFileFactory> makeNativeRuntimeFileFactory() {
  return std::make_shared<NativeRuntimeFileFactory>();
}

// Writes the prepared legacy pre-update state row once.
RuntimeOutputStatus RuntimeOutput::writePreState() noexcept {
  if (!impl_->prepared_valid || !impl_->retained_committed) {
    return RuntimeOutputStatus::kInvalidResult;
  }
  return writePreparedRow(
      *impl_->pre_file,
      impl_->prepared_pre_row,
      impl_->pre_written,
      impl_->pre_rows);
}

// Writes the prepared optional post-update state row once.
RuntimeOutputStatus RuntimeOutput::writePostState() noexcept {
  if (!impl_->options.position_log_enabled) {
    return RuntimeOutputStatus::kSuccess;
  }
  if (!impl_->prepared_valid || !impl_->retained_committed) {
    return RuntimeOutputStatus::kInvalidResult;
  }
  return writePreparedRow(
      *impl_->post_file,
      impl_->prepared_post_row,
      impl_->post_written,
      impl_->post_rows);
}

// Writes the prepared optional SO3 position/state row once.
RuntimeOutputStatus RuntimeOutput::writePosition() noexcept {
  if (!impl_->options.position_log_enabled) {
    return RuntimeOutputStatus::kSuccess;
  }
  if (!impl_->prepared_valid || !impl_->retained_committed ||
      !impl_->position_file) {
    return RuntimeOutputStatus::kInvalidResult;
  }
  return writePreparedRow(
      *impl_->position_file,
      impl_->prepared_position_row,
      impl_->position_written,
      impl_->position_rows);
}

// Writes the prepared optional streaming timing row once.
RuntimeOutputStatus RuntimeOutput::writeTiming() noexcept {
  if (!impl_->options.position_log_enabled) {
    return RuntimeOutputStatus::kSuccess;
  }
  if (!impl_->prepared_valid || !impl_->retained_committed ||
      !impl_->timing_file) {
    return RuntimeOutputStatus::kInvalidResult;
  }
  return writePreparedRow(
      *impl_->timing_file,
      impl_->prepared_timing_row,
      impl_->timing_written,
      impl_->timing_rows);
}

// Flushes every opened runtime text file in deterministic order.
RuntimeOutputStatus RuntimeOutput::flushRuntimeFiles() noexcept {
  RuntimeFile* files[] = {
      impl_->pre_file.get(),
      impl_->post_file.get(),
      impl_->debug_file.get(),
      impl_->position_file.get(),
      impl_->timing_file.get()};
  for (RuntimeFile* file : files) {
    if (file != nullptr && !file->flush()) {
      return RuntimeOutputStatus::kFileFlushFailed;
    }
  }
  return RuntimeOutputStatus::kSuccess;
}

}  // namespace ros2
}  // namespace fast_lio
