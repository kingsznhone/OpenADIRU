//===-- src/wind.c - Wind triangle calculation implementation ---*- C17 -*-===//
//
// Part of the OpenADIRU Project, under the GPLv3
// See https://www.gnu.org/licenses/gpl-3.0.en.html#license-text for license information.
//
//===----------------------------------------------------------------------===//

#include "openadiru/wind.h"
#include "openadiru/converter.h"
#include <math.h>
#include <string.h>

static double wrap_360(double deg) {
    double r = fmod(deg, 360.0);
    if (r < 0.0) r += 360.0;
    if (r >= 360.0) r -= 360.0;
    return r;
}

int wind_compute(double ground_speed_mps,
                 double track_true_deg,
                 double tas_mps,
                 double heading_true_deg,
                 double lon_deg,
                 double lat_deg,
                 Wind_Result *out) {
    if (!out) return IRU_ERR_NULL_ARG;
    if (!isfinite(ground_speed_mps) || !isfinite(track_true_deg) ||
        !isfinite(tas_mps) || !isfinite(heading_true_deg)) {
        return IRU_ERR_INVALID_DATA;
    }

    memset(out, 0, sizeof(*out));

    double trk_rad = ToRadians(track_true_deg);
    double hdg_rad = ToRadians(heading_true_deg);

    /* Ground velocity & air velocity vectors in horizontal NE plane */
    double vg_n = ground_speed_mps * cos(trk_rad);
    double vg_e = ground_speed_mps * sin(trk_rad);
    double va_n = tas_mps * cos(hdg_rad);
    double va_e = tas_mps * sin(hdg_rad);

    /* Meteorological wind vector (direction wind blows FROM): W_from = V_air - V_ground */
    double wf_n = va_n - vg_n;
    double wf_e = va_e - vg_e;

    double speed = hypot(wf_n, wf_e);
    out->wind_speed_mps = speed;

    if (speed > 1.0e-6) {
        out->wind_dir_true_deg = wrap_360(ToDegrees(atan2(wf_e, wf_n)));
        out->wind_dir_mag_deg  = iru_get_magnetic_heading(lon_deg, lat_deg, out->wind_dir_true_deg);
    } else {
        out->wind_dir_true_deg = 0.0;
        out->wind_dir_mag_deg  = 0.0;
    }

    /* Project W_from onto aircraft heading axis (headwind +) and right-wing axis (crosswind from right +) */
    double cos_h = cos(hdg_rad);
    double sin_h = sin(hdg_rad);
    out->headwind_mps  =  wf_n * cos_h + wf_e * sin_h;
    out->crosswind_mps = -wf_n * sin_h + wf_e * cos_h;

    return IRU_OK;
}

int wind_compute_from_iru(const IRU_Output *iru, double tas_mps, Wind_Result *out) {
    if (!iru || !out) return IRU_ERR_NULL_ARG;
    return wind_compute(iru->ground_speed_mps,
                        iru->track_true_deg,
                        tas_mps,
                        iru->heading_true_deg,
                        iru->lon_deg,
                        iru->lat_deg,
                        out);
}
