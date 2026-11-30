//===-- openadiru/converter.h - Unit conversion utilities -------*- C23 -*-===//
//
// Part of the OpenADIRU Project, under the GPLv3
// See https://www.gnu.org/licenses/gpl-3.0.en.html#license-text for license information.
//
//===----------------------------------------------------------------------===//

#ifndef OPENADIRU_CONVERTER_H
#define OPENADIRU_CONVERTER_H

#include "openadiru/export.h"

#define OPENADIRU_PI 3.14159265358979323846

#ifdef __cplusplus
extern "C" {
#endif

[[nodiscard]] OPENADIRU_API double mps_to_knots(double ms);
[[nodiscard]] OPENADIRU_API double knots_to_mps(double knot);
[[nodiscard]] OPENADIRU_API double kph_to_knots(double kph);
[[nodiscard]] OPENADIRU_API double knots_to_kph(double knot);
[[nodiscard]] OPENADIRU_API double feet_to_meter(double feet);
[[nodiscard]] OPENADIRU_API double meter_to_feet(double meter);
[[nodiscard]] OPENADIRU_API double inHg_to_hPa(double inHg, double OAT);
[[nodiscard]] OPENADIRU_API double hPa_to_inHg(double hPa, double OAT);
[[nodiscard]] OPENADIRU_API double ToRadians(double degrees);
[[nodiscard]] OPENADIRU_API double ToDegrees(double radians);

#ifdef __cplusplus
}
#endif

#endif /* OPENADIRU_CONVERTER_H */
