#ifndef FAST_LIO_CORE_FAST_LIO_EXPORT_HPP
#define FAST_LIO_CORE_FAST_LIO_EXPORT_HPP

/**
 * Shared-library visibility for the installed fast_lio::core API.
 *
 * Only classes explicitly marked with FAST_LIO_CORE_API are exported. Core
 * implementation classes and symbols retain hidden visibility. Consumers must
 * not define FAST_LIO_CORE_BUILDING_LIBRARY themselves.
 */
#if defined(_WIN32)
#if defined(FAST_LIO_CORE_BUILDING_LIBRARY)
#define FAST_LIO_CORE_API __declspec(dllexport)
#else
#define FAST_LIO_CORE_API __declspec(dllimport)
#endif
#elif defined(__GNUC__) || defined(__clang__)
#define FAST_LIO_CORE_API __attribute__((visibility("default")))
#else
#define FAST_LIO_CORE_API
#endif

#endif  // FAST_LIO_CORE_FAST_LIO_EXPORT_HPP
