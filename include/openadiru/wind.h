//===-- openadiru/wind.h - Wind triangle calculation helper -----*- C17 -*-===//
//
// Part of the OpenADIRU Project, under the GPLv3
// See https://www.gnu.org/licenses/gpl-3.0.en.html#license-text for license information.
//
//===----------------------------------------------------------------------===//

#ifndef OPENADIRU_WIND_H
#define OPENADIRU_WIND_H

#include "openadiru/export.h"
#include "openadiru/iru.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct Wind_Result {
    double wind_speed_mps;    /* Wind speed magnitude (m/s) */
    double wind_dir_true_deg; /* Meteorological wind direction FROM (deg True, [0, 360)) */
    double wind_dir_mag_deg;  /* Meteorological wind direction FROM (deg Mag, [0, 360)) */
    double headwind_mps;      /* Along-heading component: > 0 headwind, < 0 tailwind (m/s) */
    double crosswind_mps;     /* Across-heading component: > 0 from right, < 0 from left (m/s) */
} Wind_Result;

OPENADIRU_API int wind_compute(double ground_speed_mps,
                               double track_true_deg,
                               double tas_mps,
                               double heading_true_deg,
                               double lon_deg,
                               double lat_deg,
                               Wind_Result *out);

OPENADIRU_API int wind_compute_from_iru(const IRU_Output *iru, double tas_mps, Wind_Result *out);

#ifdef __cplusplus
}
#endif

#endif /* OPENADIRU_WIND_H */
