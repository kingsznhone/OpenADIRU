//===-- examples/demo.c - OpenADIRU full ADIRU usage example ----*- C23 -*-===//

#include "openadiru/openadiru.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

int main(void) {
    /* 1. Stateful Air Data Reference (ADC / ADR) */
    ADC_Config adc_cfg = {};
    adc_config_default(&adc_cfg);

    ADC_Context adc = {};
    if (adc_init(&adc, &adc_cfg) != ADC_OK) return EXIT_FAILURE;
    if (adc_set_qnh(&adc, 101'800.0) != ADC_OK) return EXIT_FAILURE;

    ADC_ProbeSample probe = {
        .timestamp_us = 10'000ULL,
        .valid_flags = ADC_HAS_STATIC_P | ADC_HAS_TOTAL_P | ADC_HAS_TAT | ADC_HAS_AOA,
        .static_pressure_pa = 30'000.0,
        .total_pressure_pa = 44'500.0,
        .tat_k = 245.15,
        .aoa_deg = 2.4
    };
    if (adc_feed_probe(&adc, &probe) != ADC_OK) return EXIT_FAILURE;

    ADC_Output adc_out = {};
    if (adc_get_output(&adc, &adc_out) != ADC_OK) return EXIT_FAILURE;

    printf("=== ADR (Stateful ADC) ===\n");
    printf("Mach: %.3f | CAS: %.1f kt | TAS: %.1f kt | PA: %.0f ft | Baro(QNH): %.0f ft | AOA: %.1f deg\n\n",
           adc_out.mach, mps_to_knots(adc_out.cas_mps), mps_to_knots(adc_out.tas_mps),
           meter_to_feet(adc_out.pressure_altitude_m), meter_to_feet(adc_out.baro_altitude_m),
           adc_out.aoa_deg);

    /* 2. Inertial Reference Unit (IRU: IMU + GNSS 15-state ESKF) */
    IRU_Config iru_cfg = {};
    iru_config_default_rlg(&iru_cfg);

    IRU_InitState init = {
        .timestamp_us = 0,
        .lat_deg = 40.0,
        .lon_deg = 116.0,
        .alt_m = adc_out.pressure_altitude_m,
        .vel_ned = {220.0, 20.0, 0.0},
        .roll_deg = 0.0,
        .pitch_deg = 0.0,
        .heading_deg = 0.0,
        .heading_is_magnetic = false
    };

    IRU_Context iru = {};
    if (iru_init(&iru, &iru_cfg, &init) != IRU_OK) return EXIT_FAILURE;

    constexpr double dt = 0.01;
    for (int step = 1; step <= 1'000; ++step) {
        uint64_t t_us = (uint64_t)step * 10'000ULL;

        double rm, rn;
        geo_wgs84_radii(iru.lat_rad, &rm, &rn);
        double g = geo_wgs84_gravity(iru.lat_rad, iru.alt_m);
        double sin_lat = sin(iru.lat_rad);
        double cos_lat = cos(iru.lat_rad);

        double omega_ie[3] = {OPENADIRU_WGS84_OMEGA_E * cos_lat, 0.0, -OPENADIRU_WGS84_OMEGA_E * sin_lat};
        double omega_en[3] = {
            iru.vel_ned[1] / (rn + iru.alt_m),
            -iru.vel_ned[0] / (rm + iru.alt_m),
            -(iru.vel_ned[1] * tan(iru.lat_rad)) / (rn + iru.alt_m)
        };
        double cor_w[3] = {
            2.0 * omega_ie[0] + omega_en[0],
            2.0 * omega_ie[1] + omega_en[1],
            2.0 * omega_ie[2] + omega_en[2]
        };
        double f_n[3] = {
            cor_w[1] * iru.vel_ned[2] - cor_w[2] * iru.vel_ned[1],
            cor_w[2] * iru.vel_ned[0] - cor_w[0] * iru.vel_ned[2],
            cor_w[0] * iru.vel_ned[1] - cor_w[1] * iru.vel_ned[0] - g
        };

        IRU_ImuSample sample = {
            .timestamp_us = t_us,
            .mode = IRU_IMU_MODE_RATE,
            .gyro = {omega_ie[0] + omega_en[0], omega_ie[1] + omega_en[1], omega_ie[2] + omega_en[2]},
            .accel = {f_n[0], f_n[1], f_n[2]},
            .dt_s = dt
        };
        if (iru_feed_imu(&iru, &sample) != IRU_OK) return EXIT_FAILURE;

        if (step % 100 == 0) {
            IRU_Output snap = {};
            if (iru_get_output(&iru, &snap) != IRU_OK) return EXIT_FAILURE;
            IRU_GnssSample gps = {
                .timestamp_us = t_us,
                .valid_flags = IRU_GNSS_HAS_POS | IRU_GNSS_HAS_ALT | IRU_GNSS_HAS_VEL,
                .lat_deg = snap.lat_deg,
                .lon_deg = snap.lon_deg,
                .alt_m = snap.alt_m,
                .vel_ned = {220.0, 20.0, 0.0}
            };
            if (iru_feed_gnss(&iru, &gps) != IRU_OK) return EXIT_FAILURE;
        }
    }

    IRU_Output iru_out = {};
    if (iru_get_output(&iru, &iru_out) != IRU_OK) return EXIT_FAILURE;

    printf("=== IRU ===\n");
    printf("Pos:   %.6f N, %.6f E, %.1f m\n", iru_out.lat_deg, iru_out.lon_deg, iru_out.alt_m);
    printf("Att:   Roll %.3f deg | Pitch %.3f deg | HDG %.2f T / %.2f M\n",
           iru_out.roll_deg, iru_out.pitch_deg, iru_out.heading_true_deg, iru_out.heading_mag_deg);
    printf("Track: GS %.1f kt | TRK %.2f T / %.2f M\n\n",
           mps_to_knots(iru_out.ground_speed_mps), iru_out.track_true_deg, iru_out.track_mag_deg);

    /* 3. Wind Triangle Helper (combines IRU_Output + ADC_Output) */
    Wind_Result wind = {};
    if (wind_compute_from_adiru(&iru_out, &adc_out, &wind) != IRU_OK) return EXIT_FAILURE;
    printf("=== Wind ===\n");
    printf("Wind:  %.1f kt from %.1f T (%.1f M) | Headwind: %.1f kt | Crosswind(R+): %.1f kt\n",
           mps_to_knots(wind.wind_speed_mps),
           wind.wind_dir_true_deg,
           wind.wind_dir_mag_deg,
           mps_to_knots(wind.headwind_mps),
           mps_to_knots(wind.crosswind_mps));

    return EXIT_SUCCESS;
}
