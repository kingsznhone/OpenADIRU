//===-- openadiru/export.h - Symbol visibility & version macros -*- C17 -*-===//
//
// Part of the OpenADIRU Project, under the GPLv3
// See https://www.gnu.org/licenses/gpl-3.0.en.html#license-text for license information.
//
//===----------------------------------------------------------------------===//

#ifndef OPENADIRU_EXPORT_H
#define OPENADIRU_EXPORT_H

#define OPENADIRU_VERSION_MAJOR 0
#define OPENADIRU_VERSION_MINOR 2
#define OPENADIRU_VERSION_PATCH 0

#if defined(OPENADIRU_SHARED)
#  if defined(_WIN32) || defined(__CYGWIN__)
#    if defined(OPENADIRU_BUILDING)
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

#endif /* OPENADIRU_EXPORT_H */
