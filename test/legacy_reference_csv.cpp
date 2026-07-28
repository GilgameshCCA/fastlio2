#include "legacy_reference_csv.hpp"

#include <cmath>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/stat.h>
#include <vector>

/**
 * Implementation of deterministic CSV primitives for legacy fixtures.
 *
 * The formatter rejects non-finite floating values and writes binary streams
 * explicitly with LF. It has no knowledge of individual fixture columns.
 */
namespace fast_lio {
namespace test {
namespace {

// Quotes one CSV field only when RFC delimiters require it.
std::string quoteCsv(const std::string& field) {
  if (field.find_first_of(",\"\n\r") == std::string::npos) {
    return field;
  }
  std::string quoted = "\"";
  for (char byte : field) {
    if (byte == '"') {
      quoted += "\"\"";
    } else {
      quoted += byte;
    }
  }
  quoted += '"';
  return quoted;
}

}  // namespace

std::string legacyCsvNumber(double value) {
  if (!std::isfinite(value)) {
    throw std::runtime_error("attempted to serialize NaN or Inf");
  }
  std::ostringstream stream;
  stream.imbue(std::locale::classic());
  stream << std::setprecision(
      std::numeric_limits<double>::max_digits10) << value;
  return stream.str();
}

std::string legacyCsvBoolean(bool value) {
  return value ? "1" : "0";
}

std::string legacyCsvActionToken(
    LegacyCoordinatorAction action) {
  switch (action) {
    case LegacyCoordinatorAction::kNotReady:
      return "not_ready";
    case LegacyCoordinatorAction::kFirstScanContinue:
      return "first_scan_continue";
    case LegacyCoordinatorAction::kProcessorCalled:
      return "processor_called";
  }
  throw std::runtime_error("unknown coordinator action");
}

std::string legacyOutputPath(
    const std::string& directory,
    const std::string& filename) {
  if (!directory.empty() && directory.back() == '/') {
    return directory + filename;
  }
  return directory + "/" + filename;
}

void requireLegacyOutputDirectory(const std::string& path) {
  struct stat status {};
  if (stat(path.c_str(), &status) != 0 ||
      !S_ISDIR(status.st_mode)) {
    throw std::runtime_error(
        "output directory does not exist: " + path);
  }
}

LegacyCsvWriter::LegacyCsvWriter(const std::string& path)
    : output_(path, std::ios::binary | std::ios::trunc) {
  output_.imbue(std::locale::classic());
  if (!output_) {
    throw std::runtime_error("cannot open output file: " + path);
  }
}

void LegacyCsvWriter::write(
    const std::vector<std::string>& fields) {
  for (std::size_t index = 0; index < fields.size(); ++index) {
    if (index != 0) {
      output_ << ',';
    }
    output_ << quoteCsv(fields[index]);
  }
  output_ << '\n';
  if (!output_) {
    throw std::runtime_error("failed while writing CSV output");
  }
}

}  // namespace test
}  // namespace fast_lio
