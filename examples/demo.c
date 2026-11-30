//===-- examples/demo.c - OpenADIRU usage example ---------------*- C17 -*-===//
//
// Demonstrates feeding generic IMU + GNSS samples into IRU, computing air data
// with ADC, and solving the wind triangle using the auxiliary wind helper.
//
//===----------------------------------------------------------------------===//

#include "openadiru/openadiru.h"
#include <math.h>
#include <stdio.h>

int main(void) {
    /* 1. Air Data Calculator (ADC) */
    double ambient_p = 30000.0; /* Pa */
    double total_p   = 44500.0; /* Pa */
    double tat_k     = 245.15;  /* K */

    double mach = get_mach_number(ambient_p, total_p);
    double cas  = get_calibrated_airspeed(ambient_p, total_p);
    double tas  = get_true_airspeed(mach, tat_k);
    double pa   = get_pressure_altitude(ambient_p, 101325.0);

    printf("=== ADC ===\n");
    printf("Mach: %.3f | CAS: %.1f kt | TAS: %.1f kt | PA: %.0f ft\n\n",
           mach, mps_to_knots(cas), mps_to_knots(tas), meter_to_feet(pa));

    /* 2. Inertial Reference Unit (IRU: IMU + GNSS 15-state ESKF) */
    IRU_Config cfg;
    iru_config_default_rlg(&cfg);

    IRU_InitState init = {
        .timestamp_us = 0,
        .lat_deg = 40.0,
        .lon_deg = 116.0,
        .alt_m = pa,
        .vel_ned = {220.0, 20.0, 0.0}, /* Flying mostly North with slight East drift */
        .roll_deg = 0.0,
        .pitch_deg = 0.0,
        .heading_deg = 0.0,
        .heading_is_magnetic = false
    };

    IRU_Context iru;
    iru_init(&iru, &cfg, &init);

    /* Simulate 10 seconds of level cruise at 100 Hz IMU + 1 Hz GNSS */
    const double dt = 0.01;
    for (int step = 1; step <= 1000; ++step) {
        uint64_t t_us = (uint64_t)step * 10000ULL;

        double rm, rn;
        geo_wgs84_radii(iru.lat_rad, &rm, &rn);
        double g = geo_wgs84_gravity(iru.lat_rad, iru.alt_m);
        double sin_lat = sin(iru.lat_rad);
        double cos_lat = cos(iru.lat_rad);

        /* Ideal laser gyro reading for level straight flight (Earth rate + transport rate) */
        double omega_ie[3] = {7.292115e-5 * cos_lat, 0.0, -7.292115e-5 * sin_lat};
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
        /* Specific force required for constant NED velocity */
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
        iru_feed_imu(&iru, &sample);

        if (step % 100 == 0) {
            IRU_Output snap;
            iru_get_output(&iru, &snap);
            IRU_GnssSample gps = {
                .timestamp_us = t_us,
                .valid_flags = IRU_GNSS_HAS_POS | IRU_GNSS_HAS_ALT | IRU_GNSS_HAS_VEL,
                .lat_deg = snap.lat_deg,
                .lon_deg = snap.lon_deg,
                .alt_m = snap.alt_m,
                .vel_ned = {220.0, 20.0, 0.0}
            };
            iru_feed_gnss(&iru, &gps);
        }
    }

    IRU_Output out;
    iru_get_output(&iru, &out);

    printf("=== IRU ===\n");
    printf("Pos:   %.6f N, %.6f E, %.1f m\n", out.lat_deg, out.lon_deg, out.alt_m);
    printf("Att:   Roll %.3f deg | Pitch %.3f deg | HDG %.2f T / %.2f M\n",
           out.roll_deg, out.pitch_deg, out.heading_true_deg, out.heading_mag_deg);
    printf("Track: GS %.1f kt | TRK %.2f T / %.2f M\n\n",
           mps_to_knots(out.ground_speed_mps), out.track_true_deg, out.track_mag_deg);

    /* 3. Wind Triangle Helper (combines ADC TAS + IRU output) */
    Wind_Result wind;
    wind_compute_from_iru(&out, tas, &wind);
    printf("=== Wind ===\n");
    printf("Wind:  %.1f kt from %.1f T (%.1f M) | Headwind: %.1f kt | Crosswind(R+): %.1f kt\n",
           mps_to_knots(wind.wind_speed_mps),
           wind.wind_dir_true_deg,
           wind.wind_dir_mag_deg,
           mps_to_knots(wind.headwind_mps),
           mps_to_knots(wind.crosswind_mps));

    return 0;
}
