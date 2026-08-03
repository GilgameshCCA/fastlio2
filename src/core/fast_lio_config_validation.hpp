#ifndef FAST_LIO_CORE_FAST_LIO_CONFIG_VALIDATION_HPP
#define FAST_LIO_CORE_FAST_LIO_CONFIG_VALIDATION_HPP

#include "fast_lio/core/fast_lio_config.hpp"

namespace fast_lio {
namespace core {
namespace detail {

/**
 * Source-only validation interfaces shared by owning core modules.
 *
 * Each function checks only its declared value boundary and creates no
 * frontend, filter, map, result pool, thread, or other runtime owner. Module
 * constructors and FastLioCore construction must use these interfaces instead
 * of maintaining divergent copies of configuration rules.
 */

// Rejects invalid Mid-360 preprocessing values.
void validateMid360PreprocessorConfig(
    const Mid360PreprocessorConfig& config);

// Rejects invalid frontend preprocessing, clock, or capacity values.
void validateSensorFrontendConfig(
    const SensorFrontendConfig& config);

// Rejects invalid mapping numeric values, rotation, or map-node limit.
void validateMappingConfig(const MappingConfig& config);

// Rejects invalid integrated values and fixed-result-pool arithmetic.
void validateFastLioCoreConfig(const FastLioCoreConfig& config);

}  // namespace detail
}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_FAST_LIO_CONFIG_VALIDATION_HPP
