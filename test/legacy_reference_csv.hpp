#ifndef FAST_LIO_TEST_LEGACY_REFERENCE_CSV_HPP
#define FAST_LIO_TEST_LEGACY_REFERENCE_CSV_HPP

#include "legacy_reference_fixture_types.hpp"

#include <array>
#include <fstream>
#include <locale>
#include <sstream>
#include <string>
#include <vector>

/**
 * Small test-only deterministic CSV formatting utility.
 *
 * Public interface: format finite numbers and write fixed-column rows with
 * classic-locale RFC-compatible quoting and LF endings.
 *
 * Usage example:
 *   LegacyCsvWriter writer(output_path);
 *   writer.write({"event_index", legacyCsvInteger(0)});
 *
 * Boundaries: this utility knows no fixture schema and performs no legacy
 * processing. Production code must not include or install it.
 */
namespace fast_lio {
namespace test {

// Converts one finite floating value with double max_digits10 precision.
std::string legacyCsvNumber(double value);

// Converts one boolean to the stable 0 or 1 spelling.
std::string legacyCsvBoolean(bool value);

// Converts one observable coordinator action to its stable schema token.
std::string legacyCsvActionToken(LegacyCoordinatorAction action);

// Returns an output path without Boost or filesystem libraries.
std::string legacyOutputPath(
    const std::string& directory,
    const std::string& filename);

// Confirms that the CLI output path already names a directory.
void requireLegacyOutputDirectory(const std::string& path);

// Converts any integral value to its locale-independent decimal spelling.
template <typename Integer>
std::string legacyCsvInteger(Integer value) {
  std::ostringstream stream;
  stream.imbue(std::locale::classic());
  stream << value;
  return stream.str();
}

// Writes fixed-column CSV rows using the classic locale and LF endings.
class LegacyCsvWriter {
 public:
  // Opens one output file and writes no implicit content.
  explicit LegacyCsvWriter(const std::string& path);

  // Writes one complete row with RFC-compatible field quoting.
  void write(const std::vector<std::string>& fields);

 private:
  std::ofstream output_;
};

}  // namespace test
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_LEGACY_REFERENCE_CSV_HPP
