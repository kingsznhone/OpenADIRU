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
#define OPENADIRU_VERSION_MINOR 2
#define OPENADIRU_VERSION_PATCH 0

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

#endif /* OPENADIRU_EXPORT_H */
