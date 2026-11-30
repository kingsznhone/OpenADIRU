//===-- src/wind.c - Wind triangle calculation implementation ---*- C23 -*-===//

#include "openadiru/wind.h"
#include "openadiru/converter.h"
#include "openadiru/geo.h"
#include <math.h>

int wind_compute(double ground_speed_mps,
                 double track_true_deg,
                 double tas_mps,
                 double heading_true_deg,
                 double lon_deg,
                 double lat_deg,
                 Wind_Result *out) {
    if (out == nullptr) return IRU_ERR_NULL_ARG;
    if (!isfinite(ground_speed_mps) || !isfinite(track_true_deg) ||
        !isfinite(tas_mps) || !isfinite(heading_true_deg)) {
        return IRU_ERR_INVALID_DATA;
    }

    *out = (Wind_Result){};

    double trk_rad = ToRadians(track_true_deg);
    double hdg_rad = ToRadians(heading_true_deg);

    double vg_n = ground_speed_mps * cos(trk_rad);
    double vg_e = ground_speed_mps * sin(trk_rad);
    double va_n = tas_mps * cos(hdg_rad);
    double va_e = tas_mps * sin(hdg_rad);

    /* Meteorological wind FROM vector: W_from = V_air - V_ground */
    double wf_n = va_n - vg_n;
    double wf_e = va_e - vg_e;

    double speed = hypot(wf_n, wf_e);
    out->wind_speed_mps = speed;

    if (speed > 1.0e-6) {
        out->wind_dir_true_deg = geo_wrap_deg_360(ToDegrees(atan2(wf_e, wf_n)));
        out->wind_dir_mag_deg  = iru_get_magnetic_heading(lon_deg, lat_deg, out->wind_dir_true_deg);
    }

    double cos_h = cos(hdg_rad);
    double sin_h = sin(hdg_rad);
    out->headwind_mps  =  wf_n * cos_h + wf_e * sin_h;
    out->crosswind_mps = -wf_n * sin_h + wf_e * cos_h;

    return IRU_OK;
}

int wind_compute_from_iru(const IRU_Output *iru, double tas_mps, Wind_Result *out) {
    if (iru == nullptr || out == nullptr) return IRU_ERR_NULL_ARG;
    return wind_compute(iru->ground_speed_mps,
                        iru->track_true_deg,
                        tas_mps,
                        iru->heading_true_deg,
                        iru->lon_deg,
                        iru->lat_deg,
                        out);
}

int wind_compute_from_adiru(const IRU_Output *iru, const ADC_Output *adc, Wind_Result *out) {
    if (iru == nullptr || adc == nullptr || out == nullptr) return IRU_ERR_NULL_ARG;
    if ((adc->valid_outputs & ADC_OUT_TEMP_TAS) == 0) return IRU_ERR_INVALID_DATA;
    return wind_compute_from_iru(iru, adc->tas_mps, out);
}
