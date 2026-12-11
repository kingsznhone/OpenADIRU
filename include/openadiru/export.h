//===-- openadiru/export.h - Symbol visibility & C23 helpers ----*- C23 -*-===//
//
// Part of the OpenADIRU Project, under the GPLv3
// See https://www.gnu.org/licenses/gpl-3.0.en.html#license-text for license information.
//
//===----------------------------------------------------------------------===//

#ifndef OPENADIRU_EXPORT_H
#define OPENADIRU_EXPORT_H

#include <stddef.h>
#include <stdint.h>

#define OPENADIRU_VERSION_MAJOR 0
#define OPENADIRU_VERSION_MINOR 3
#define OPENADIRU_VERSION_PATCH 0

#define OPENADIRU_STR_HELPER_(x) #x
#define OPENADIRU_STR_(x)        OPENADIRU_STR_HELPER_(x)
#define OPENADIRU_VERSION_STRING \
    OPENADIRU_STR_(OPENADIRU_VERSION_MAJOR) "." \
    OPENADIRU_STR_(OPENADIRU_VERSION_MINOR) "." \
    OPENADIRU_STR_(OPENADIRU_VERSION_PATCH)

/* Symbol export/import macro for static and shared (DLL/SO) builds */
#ifdef OPENADIRU_SHARED
#  if defined(_WIN32) || defined(__CYGWIN__)
#    ifdef OPENADIRU_BUILDING
#      define OPENADIRU_API __declspec(dllexport)
#    else
#      define OPENADIRU_API __declspec(dllimport)
#    endif
#  elif defined(__GNUC__) || defined(__clang__)
#    define OPENADIRU_API __attribute__((visibility("default")))
#  else
#    define OPENADIRU_API
#  endif
#else
#  define OPENADIRU_API
#endif

/* Require ISO C23 (-std=c23 / -std=c2x) for C or C++17+ for C++ consumers */
#if defined(__cplusplus)
#  if __cplusplus < 201703L && (!defined(_MSVC_LANG) || _MSVC_LANG < 201703L)
#    error "OpenADIRU public headers require C++17 or newer when included from C++."
#  endif
#elif !(defined(_MSC_VER) && !defined(__clang__))
#  if !defined(__STDC_VERSION__) || __STDC_VERSION__ < 202000L
#    error "OpenADIRU public headers require ISO C23 (compile with -std=c23)."
#  endif
#endif

/* Minimal compatibility shim strictly for MSVC cl.exe (/std:clatest), which
 * does not yet implement C23 nullptr, constexpr, bare bool, or enum underlying
 * types. Clang (-std=c23), GCC (-std=c23), and C++ use native keywords directly. */
#if defined(_MSC_VER) && !defined(__clang__) && !defined(__cplusplus)
#  include <stdbool.h>
#  ifndef nullptr
#    define nullptr NULL
#  endif
#  ifndef constexpr
#    define constexpr const
#  endif
#  define OPENADIRU_ENUM_BASE(type)
#else
#  define OPENADIRU_ENUM_BASE(type) : type
#endif

static_assert(sizeof(double) == 8);

#ifdef __cplusplus
extern "C" {
#endif

[[nodiscard]] OPENADIRU_API const char *openadiru_version_string(void);

#ifdef __cplusplus
}
#endif

#endif /* OPENADIRU_EXPORT_H */
