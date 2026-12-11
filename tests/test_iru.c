//===-- tests/test_iru.c - Geo, Strapdown INS & 15-state ESKF ---*- C23 -*-===//

#include "openadiru/geo.h"
#include "openadiru/iru.h"
#include "openadiru/vincenty.h"
#include "test_common.h"
#include <string.h>

static void compute_ideal_imu(double lat_rad, double alt_m,
                              const double v_ned[3], const double a_ned[3],
                              const double q_bn[4], const double omega_nb_b[3],
                              double gyro_b_out[3], double accel_b_out[3]) {
    double rm, rn;
    geo_wgs84_radii(lat_rad, &rm, &rn);
    double g = geo_wgs84_gravity(lat_rad, alt_m);
    double sin_lat = sin(lat_rad);
    double cos_lat = cos(lat_rad);

    double omega_ie_n[3] = {OPENADIRU_WGS84_OMEGA_E * cos_lat, 0.0, -OPENADIRU_WGS84_OMEGA_E * sin_lat};
    double omega_en_n[3] = {
        v_ned[1] / (rn + alt_m),
        -v_ned[0] / (rm + alt_m),
        -(v_ned[1] * sin_lat / cos_lat) / (rn + alt_m)
    };
    double omega_in_n[3] = {
        omega_ie_n[0] + omega_en_n[0],
        omega_ie_n[1] + omega_en_n[1],
        omega_ie_n[2] + omega_en_n[2]
    };
    double cor_w[3] = {
        2.0 * omega_ie_n[0] + omega_en_n[0],
        2.0 * omega_ie_n[1] + omega_en_n[1],
        2.0 * omega_ie_n[2] + omega_en_n[2]
    };
    double cor_acc[3] = {
        cor_w[1] * v_ned[2] - cor_w[2] * v_ned[1],
        cor_w[2] * v_ned[0] - cor_w[0] * v_ned[2],
        cor_w[0] * v_ned[1] - cor_w[1] * v_ned[0]
    };
    double f_n[3] = {
        a_ned[0] + cor_acc[0],
        a_ned[1] + cor_acc[1],
        a_ned[2] + cor_acc[2] - g
    };

    double C_bn[3][3];
    geo_quat_to_dcm(q_bn, C_bn);
    for (int i = 0; i < 3; ++i) {
        double omega_in_b = C_bn[0][i] * omega_in_n[0] +
                            C_bn[1][i] * omega_in_n[1] +
                            C_bn[2][i] * omega_in_n[2];
        gyro_b_out[i]  = omega_nb_b[i] + omega_in_b;
        accel_b_out[i] = C_bn[0][i] * f_n[0] + C_bn[1][i] * f_n[1] + C_bn[2][i] * f_n[2];
    }
}

static void test_geo_and_defensive_errors(void) {
    /* Euler <-> Quat roundtrip + double-cover q == -q equivalence + zero-norm guard */
    double cases[4][3] = {
        {0.0, 0.0, 0.0},
        {15.5, -8.2, 237.4},
        {-42.0, 25.0, 359.5},
        {120.0, 45.0, 90.0}
    };
    for (int i = 0; i < 4; ++i) {
        double q[4], q_neg[4], r, p, y, r2, p2, y2;
        geo_euler_to_quat(ToRadians(cases[i][0]), ToRadians(cases[i][1]), ToRadians(cases[i][2]), q);
        for (int j = 0; j < 4; ++j) q_neg[j] = -q[j];
        geo_quat_to_euler(q, &r, &p, &y);
        geo_quat_to_euler(q_neg, &r2, &p2, &y2);
        EXPECT_NEAR(test_angle_diff_deg(ToDegrees(r), cases[i][0]), 0.0, 1e-9, "roll roundtrip");
        EXPECT_NEAR(test_angle_diff_deg(ToDegrees(p), cases[i][1]), 0.0, 1e-9, "pitch roundtrip");
        EXPECT_NEAR(test_angle_diff_deg(ToDegrees(y), cases[i][2]), 0.0, 1e-9, "yaw roundtrip");
        EXPECT_NEAR(test_angle_diff_deg(ToDegrees(r2), cases[i][0]), 0.0, 1e-9, "-q roll equiv");
        EXPECT_NEAR(test_angle_diff_deg(ToDegrees(y2), cases[i][2]), 0.0, 1e-9, "-q yaw equiv");
    }

    double q_zero[4] = {};
    geo_quat_normalize(q_zero);
    EXPECT_NEAR(q_zero[0], 1.0, 1e-12, "zero quat normalizes to identity");

    /* IRU defensive error checks */
    IRU_Context ctx = {};
    IRU_Output out = {};
    IRU_ImuSample imu = {.timestamp_us = 10'000ULL, .dt_s = 0.01};
    IRU_GnssSample gps = {.timestamp_us = 10'000ULL, .valid_flags = IRU_GNSS_HAS_POS};

    EXPECT_TRUE(iru_init(nullptr, nullptr, nullptr) == IRU_ERR_NULL_ARG, "init null");
    EXPECT_TRUE(iru_feed_imu(&ctx, &imu) == IRU_ERR_NOT_INITIALIZED, "imu before init");
    EXPECT_TRUE(iru_feed_gnss(&ctx, &gps) == IRU_ERR_NOT_INITIALIZED, "gnss before init");
    EXPECT_TRUE(iru_get_output(&ctx, &out) == IRU_ERR_NOT_INITIALIZED, "output before init");

    IRU_InitState bad_init = {.lat_deg = NAN, .lon_deg = 0.0, .alt_m = 0.0};
    EXPECT_TRUE(iru_init(&ctx, nullptr, &bad_init) == IRU_ERR_INVALID_DATA, "NaN init rejected");

    IRU_InitState good_init = {.lat_deg = 40.0, .lon_deg = 116.0, .alt_m = 0.0};
    EXPECT_TRUE(iru_init(&ctx, nullptr, &good_init) == IRU_OK, "default init ok");

    IRU_ImuSample nan_imu = {.timestamp_us = 10'000ULL, .gyro = {NAN, 0.0, 0.0}, .dt_s = 0.01};
    EXPECT_TRUE(iru_feed_imu(&ctx, &nan_imu) == IRU_ERR_INVALID_DATA, "NaN gyro rejected");

    IRU_ImuSample huge_dt = {.timestamp_us = 2'000'000ULL, .dt_s = 5.0};
    EXPECT_TRUE(iru_feed_imu(&ctx, &huge_dt) == IRU_ERR_INVALID_DT, "excessive dt rejected");

    /* Auto dt from timestamp_us (dt_s == 0) */
    IRU_ImuSample t1 = {.timestamp_us = 100'000ULL, .accel = {0.0, 0.0, -9.8}, .dt_s = 0.0};
    IRU_ImuSample t2 = {.timestamp_us = 110'000ULL, .accel = {0.0, 0.0, -9.8}, .dt_s = 0.0};
    IRU_ImuSample t_back = {.timestamp_us = 105'000ULL, .accel = {0.0, 0.0, -9.8}, .dt_s = 0.0};
    EXPECT_TRUE(iru_feed_imu(&ctx, &t1) == IRU_OK, "first auto-dt seeds timestamp");
    EXPECT_TRUE(iru_feed_imu(&ctx, &t2) == IRU_OK, "second auto-dt propagates");
    EXPECT_TRUE(iru_feed_imu(&ctx, &t_back) == IRU_ERR_INVALID_DT, "backward timestamp rejected");
}

static void test_stationary_and_transport_rate(void) {
    constexpr double dt = 0.01;
    constexpr int steps = 60'000; /* 600 s */

    /* Stationary Earth-rate compensation (mixed RATE & DELTA modes) */
    {
        IRU_Config cfg = {};
        iru_config_default_rlg(&cfg);
        IRU_InitState init = {
            .lat_deg = 40.0, .lon_deg = 116.0, .alt_m = 50.0,
            .roll_deg = 5.0, .pitch_deg = 3.0, .heading_deg = 127.0
        };
        IRU_Context ctx = {};
        EXPECT_TRUE(iru_init(&ctx, &cfg, &init) == IRU_OK, "stationary init");

        double q_true[4], zero[3] = {};
        geo_euler_to_quat(ToRadians(5.0), ToRadians(3.0), ToRadians(127.0), q_true);

        for (int k = 1; k <= steps; ++k) {
            double gb[3], ab[3];
            compute_ideal_imu(ToRadians(40.0), 50.0, zero, zero, q_true, zero, gb, ab);
            IRU_ImuSample s = {
                .timestamp_us = (uint64_t)k * 10'000ULL,
                .mode = (k % 2 == 0) ? IRU_IMU_MODE_DELTA : IRU_IMU_MODE_RATE,
                .dt_s = dt
            };
            double scale = (s.mode == IRU_IMU_MODE_DELTA) ? dt : 1.0;
            for (int i = 0; i < 3; ++i) { s.gyro[i] = gb[i] * scale; s.accel[i] = ab[i] * scale; }
            EXPECT_TRUE(iru_feed_imu(&ctx, &s) == IRU_OK, "stationary feed");
        }
        IRU_Output out = {};
        EXPECT_TRUE(iru_get_output(&ctx, &out) == IRU_OK, "stationary output");
        EXPECT_NEAR(out.roll_deg, 5.0, 1e-4, "stationary roll");
        EXPECT_NEAR(out.pitch_deg, 3.0, 1e-4, "stationary pitch");
        EXPECT_NEAR(test_angle_diff_deg(out.heading_true_deg, 127.0), 0.0, 1e-4, "stationary heading");
        EXPECT_NEAR(VincentyInvDistance(40.0, 116.0, out.lat_deg, out.lon_deg), 0.0, 1e-2, "stationary drift");
    }

    /* 150 km Eastbound at 45N: roll curvature + meridian convergence + Coriolis */
    {
        IRU_Config cfg = {};
        iru_config_default_rlg(&cfg);
        IRU_InitState init = {
            .lat_deg = 45.0, .lon_deg = 100.0, .alt_m = 10'000.0,
            .vel_ned = {0.0, 250.0, 0.0}, .heading_deg = 90.0
        };
        IRU_Context ctx = {};
        EXPECT_TRUE(iru_init(&ctx, &cfg, &init) == IRU_OK, "east init");

        double lat_true = ToRadians(45.0), lon_true = ToRadians(100.0);
        double v_true[3] = {0.0, 250.0, 0.0}, zero[3] = {}, q_true[4];
        geo_euler_to_quat(0.0, 0.0, ToRadians(90.0), q_true);

        for (int k = 1; k <= steps; ++k) {
            double gb[3], ab[3];
            compute_ideal_imu(lat_true, 10'000.0, v_true, zero, q_true, zero, gb, ab);
            IRU_ImuSample s = {.timestamp_us = (uint64_t)k * 10'000ULL, .mode = IRU_IMU_MODE_RATE,
                               .gyro = {gb[0], gb[1], gb[2]}, .accel = {ab[0], ab[1], ab[2]}, .dt_s = dt};
            EXPECT_TRUE(iru_feed_imu(&ctx, &s) == IRU_OK, "east feed");
            double rm, rn;
            geo_wgs84_radii(lat_true, &rm, &rn);
            lon_true += v_true[1] / ((rn + 10'000.0) * cos(lat_true)) * dt;
        }
        IRU_Output out = {};
        EXPECT_TRUE(iru_get_output(&ctx, &out) == IRU_OK, "east output");
        EXPECT_NEAR(out.pitch_deg, 0.0, 1e-3, "eastbound 45N pitch");
        EXPECT_NEAR(out.roll_deg, 0.0, 1e-3, "eastbound 45N roll");
        EXPECT_NEAR(test_angle_diff_deg(out.heading_true_deg, 90.0), 0.0, 1e-3, "eastbound 45N heading");
        EXPECT_NEAR(out.lon_deg, ToDegrees(lon_true), 1e-4, "eastbound 45N lon");
    }
}

static void test_3d_banked_climbing_turn(void) {
    /* 60s pure inertial 3D banked climbing turn (Roll 30 deg, Pitch +5 deg, climb +5 m/s, 180 deg turn) */
    IRU_Config cfg = {};
    iru_config_default_rlg(&cfg);

    constexpr double roll_rad  = 30.0 * (OPENADIRU_PI / 180.0);
    constexpr double pitch_rad =  5.0 * (OPENADIRU_PI / 180.0);
    constexpr double yaw_rate  =  3.0 * (OPENADIRU_PI / 180.0); /* 3 deg/s standard rate turn */
    constexpr double vh        = 100.0;
    constexpr double vd        = -5.0; /* Climbing +5 m/s */
    constexpr double dt        = 0.01;

    IRU_InitState init = {
        .lat_deg = 35.0, .lon_deg = 120.0, .alt_m = 2'000.0,
        .vel_ned = {vh, 0.0, vd},
        .roll_deg = 30.0, .pitch_deg = 5.0, .heading_deg = 0.0
    };
    IRU_Context ctx = {};
    EXPECT_TRUE(iru_init(&ctx, &cfg, &init) == IRU_OK, "3D turn init");

    double lat = ToRadians(35.0), alt = 2'000.0, yaw = 0.0;
    double omega_nb_b[3] = {
        -sin(pitch_rad) * yaw_rate,
         sin(roll_rad) * cos(pitch_rad) * yaw_rate,
         cos(roll_rad) * cos(pitch_rad) * yaw_rate
    };

    for (int k = 1; k <= 6'000; ++k) {
        double yaw_mid = yaw + 0.5 * yaw_rate * dt;
        double q_mid[4];
        geo_euler_to_quat(roll_rad, pitch_rad, yaw_mid, q_mid);

        double v_mid[3] = {vh * cos(yaw_mid), vh * sin(yaw_mid), vd};
        double a_mid[3] = {-vh * yaw_rate * sin(yaw_mid), vh * yaw_rate * cos(yaw_mid), 0.0};
        double gb[3], ab[3];
        compute_ideal_imu(lat, alt, v_mid, a_mid, q_mid, omega_nb_b, gb, ab);

        IRU_ImuSample s = {.timestamp_us = (uint64_t)k * 10'000ULL, .mode = IRU_IMU_MODE_RATE,
                           .gyro = {gb[0], gb[1], gb[2]}, .accel = {ab[0], ab[1], ab[2]}, .dt_s = dt};
        EXPECT_TRUE(iru_feed_imu(&ctx, &s) == IRU_OK, "3D turn feed");

        double rm, rn;
        geo_wgs84_radii(lat, &rm, &rn);
        lat += v_mid[0] / (rm + alt) * dt;
        alt -= vd * dt;
        yaw += yaw_rate * dt;
    }

    IRU_Output out = {};
    EXPECT_TRUE(iru_get_output(&ctx, &out) == IRU_OK, "3D turn output");
    EXPECT_NEAR(out.roll_deg, 30.0, 0.02, "3D banked turn roll");
    EXPECT_NEAR(out.pitch_deg, 5.0, 0.02, "3D banked turn pitch");
    EXPECT_NEAR(test_angle_diff_deg(out.heading_true_deg, 180.0), 0.0, 0.05, "3D banked turn 180 deg yaw");
    EXPECT_NEAR(out.alt_m, 2'300.0, 0.5, "3D banked turn climb altitude");
}

static void test_antimeridian_track_gate_mag_and_baro(void) {
    /* 1. Antimeridian (+179.95E -> -179.8W) + IRU_GNSS_HAS_TRACK + innovation gate outlier rejection */
    {
        IRU_Config cfg = {};
        iru_config_default_rlg(&cfg);
        cfg.innovation_gate_sigma = 5.0;

        IRU_InitState init = {
            .lat_deg = 20.0, .lon_deg = 179.95, .alt_m = 10'000.0,
            .vel_ned = {0.0, 250.0, 0.0}, .heading_deg = 90.0
        };
        IRU_Context ctx = {};
        EXPECT_TRUE(iru_init(&ctx, &cfg, &init) == IRU_OK, "antimeridian init");

        double lat = ToRadians(20.0), lon = ToRadians(179.95);
        double v_true[3] = {0.0, 250.0, 0.0}, zero[3] = {}, q_true[4];
        geo_euler_to_quat(0.0, 0.0, ToRadians(90.0), q_true);

        constexpr double dt = 0.01;
        for (int k = 1; k <= 6'000; ++k) {
            uint64_t t_us = (uint64_t)k * 10'000ULL;
            double gb[3], ab[3];
            compute_ideal_imu(lat, 10'000.0, v_true, zero, q_true, zero, gb, ab);
            IRU_ImuSample s = {.timestamp_us = t_us, .mode = IRU_IMU_MODE_RATE,
                               .gyro = {gb[0], gb[1], gb[2]}, .accel = {ab[0], ab[1], ab[2]}, .dt_s = dt};
            EXPECT_TRUE(iru_feed_imu(&ctx, &s) == IRU_OK, "antimeridian imu");

            double rm, rn;
            geo_wgs84_radii(lat, &rm, &rn);
            lon = geo_wrap_rad_pi(lon + v_true[1] / ((rn + 10'000.0) * cos(lat)) * dt);

            if (k % 50 == 0) {
                IRU_GnssSample gps = {
                    .timestamp_us = t_us,
                    .valid_flags = IRU_GNSS_HAS_POS | IRU_GNSS_HAS_ALT | IRU_GNSS_HAS_TRACK,
                    .lat_deg = 20.0, .lon_deg = ToDegrees(lon), .alt_m = 10'000.0,
                    .ground_speed_mps = 250.0, .track_true_deg = 90.0
                };
                EXPECT_TRUE(iru_feed_gnss(&ctx, &gps) == IRU_OK, "antimeridian GNSS TRACK ok");
            }
        }

        IRU_Output out = {};
        EXPECT_TRUE(iru_get_output(&ctx, &out) == IRU_OK, "antimeridian output");
        EXPECT_TRUE(out.lon_deg < -179.0 && out.lon_deg > -180.0, "crossed +180 into West hemisphere");
        EXPECT_NEAR(VincentyInvDistance(20.0, ToDegrees(lon), out.lat_deg, out.lon_deg), 0.0, 2.0, "antimeridian pos err");

        /* Inject 500 m GPS spoof spike -> must be rejected by 5-sigma innovation gate */
        IRU_GnssSample spoof = {
            .timestamp_us = 60'010'000ULL,
            .valid_flags = IRU_GNSS_HAS_POS,
            .lat_deg = 20.005, .lon_deg = out.lon_deg, .h_acc_m = 2.0
        };
        EXPECT_TRUE(iru_feed_gnss(&ctx, &spoof) == IRU_ERR_OUTLIER_REJECTED, "500m GPS outlier rejected");
    }

    /* 2. Magnetic heading fusion across 0/360 wrap + polar blackout rejection */
    {
        IRU_Config cfg = {};
        iru_config_default_rlg(&cfg);
        cfg.init_heading_sigma_deg = 10.0;
        IRU_InitState init = {.lat_deg = 40.0, .lon_deg = 116.0, .alt_m = 0.0, .heading_deg = 4.0};
        IRU_Context ctx = {};
        EXPECT_TRUE(iru_init(&ctx, &cfg, &init) == IRU_OK, "mag wrap init");

        double mag_for_359T = iru_get_magnetic_heading(116.0, 40.0, 359.0);
        for (int k = 1; k <= 20; ++k) {
            IRU_MagSample m = {.timestamp_us = (uint64_t)k * 100'000ULL, .heading_mag_deg = mag_for_359T, .heading_acc_deg = 1.0};
            EXPECT_TRUE(iru_feed_mag(&ctx, &m) == IRU_OK, "mag update ok");
        }
        IRU_Output out = {};
        EXPECT_TRUE(iru_get_output(&ctx, &out) == IRU_OK, "mag output ok");
        EXPECT_NEAR(test_angle_diff_deg(out.heading_true_deg, 359.0), 0.0, 0.5, "mag converged across 0/360");

        /* Polar UNRELIABLE blackout zone rejects magnetic heading */
        IRU_InitState polar = {.lat_deg = 89.0, .lon_deg = -121.0, .alt_m = 0.0, .heading_deg = 0.0};
        EXPECT_TRUE(iru_init(&ctx, &cfg, &polar) == IRU_OK, "polar init");
        IRU_MagSample m_pole = {.timestamp_us = 100'000ULL, .heading_mag_deg = 10.0, .heading_acc_deg = 2.0};
        EXPECT_TRUE(iru_feed_mag(&ctx, &m_pole) == IRU_ERR_OUTLIER_REJECTED, "polar BOZ rejects mag");
    }

    /* 3. Baro altitude vertical channel damping during GNSS outage */
    {
        IRU_Config cfg = {};
        iru_config_default_mems(&cfg);
        IRU_InitState init = {.lat_deg = 30.0, .lon_deg = 120.0, .alt_m = 5'000.0};
        IRU_Context ctx_free = {}, ctx_baro = {};
        EXPECT_TRUE(iru_init(&ctx_free, &cfg, &init) == IRU_OK, "free init");
        EXPECT_TRUE(iru_init(&ctx_baro, &cfg, &init) == IRU_OK, "baro init");

        double q_lvl[4], zero[3] = {};
        geo_euler_to_quat(0.0, 0.0, 0.0, q_lvl);
        constexpr double dt = 0.02;

        for (int k = 1; k <= 6'000; ++k) { /* 120 s with 0.05 m/s^2 vertical accel bias */
            uint64_t t_us = (uint64_t)k * 20'000ULL;
            double gb[3], ab[3];
            compute_ideal_imu(ToRadians(30.0), 5'000.0, zero, zero, q_lvl, zero, gb, ab);
            ab[2] += 0.05; /* Unmodeled z-accel bias causes vertical divergence without damping */

            IRU_ImuSample s = {.timestamp_us = t_us, .mode = IRU_IMU_MODE_RATE,
                               .gyro = {gb[0], gb[1], gb[2]}, .accel = {ab[0], ab[1], ab[2]}, .dt_s = dt};
            EXPECT_TRUE(iru_feed_imu(&ctx_free, &s) == IRU_OK, "free imu");
            EXPECT_TRUE(iru_feed_imu(&ctx_baro, &s) == IRU_OK, "baro imu");
            if (k % 10 == 0) {
                EXPECT_TRUE(iru_feed_baro_alt(&ctx_baro, t_us, 5'000.0, 1.0) == IRU_OK, "baro alt damp");
            }
        }
        IRU_Output o_free = {}, o_baro = {};
        EXPECT_TRUE(iru_get_output(&ctx_free, &o_free) == IRU_OK, "free out");
        EXPECT_TRUE(iru_get_output(&ctx_baro, &o_baro) == IRU_OK, "baro out");
        EXPECT_TRUE(fabs(o_free.alt_m - 5'000.0) > 200.0, "undamped vertical channel diverges");
        EXPECT_TRUE(fabs(o_baro.alt_m - 5'000.0) < 2.0, "baro-damped vertical channel stays locked");
    }
}

static void test_eskf_gnss_fusion(void) {
    IRU_Config cfg = {};
    iru_config_default_mems(&cfg);
    cfg.init_tilt_sigma_deg = 4.0;
    cfg.init_heading_sigma_deg = 8.0;
    cfg.init_accel_bias_sigma_m_s2 = 0.25;
    cfg.init_gyro_bias_sigma_rad_s = 0.005;
    cfg.gnss_timeout_s = 3.0;

    double lat_true = ToRadians(30.0), lon_true = ToRadians(120.0), alt_true = 1'000.0;
    double yaw_true = ToRadians(90.0);

    IRU_InitState init = {
        .lat_deg = 30.0001, .lon_deg = 119.9999, .alt_m = 1'012.0,
        .vel_ned = {0.5, 79.5, 0.2},
        .roll_deg = 2.0, .pitch_deg = -2.0, .heading_deg = 95.0
    };
    IRU_Context ctx = {};
    EXPECT_TRUE(iru_init(&ctx, &cfg, &init) == IRU_OK, "eskf init ok");

    constexpr double true_ba[3] = {0.12, -0.09, 0.10};
    constexpr double true_bg[3] = {0.0015, -0.0012, 0.0020};
    constexpr double dt = 0.01;

    for (int k = 1; k <= 12'000; ++k) {
        double t = k * dt;
        uint64_t t_us = (uint64_t)k * 10'000ULL;

        double turn_rate = 0.04 * sin(2.0 * OPENADIRU_PI * t / 40.0);
        double speed     = 80.0 + 15.0 * sin(2.0 * OPENADIRU_PI * t / 30.0);
        double speed_dot = 15.0 * (2.0 * OPENADIRU_PI / 30.0) * cos(2.0 * OPENADIRU_PI * t / 30.0);
        yaw_true += turn_rate * dt;

        double q_true[4];
        geo_euler_to_quat(0.0, 0.0, yaw_true, q_true);

        double v_true[3] = {speed * cos(yaw_true), speed * sin(yaw_true), 0.0};
        double a_true[3] = {
            speed_dot * cos(yaw_true) - speed * sin(yaw_true) * turn_rate,
            speed_dot * sin(yaw_true) + speed * cos(yaw_true) * turn_rate,
            0.0
        };
        double omega_nb_b[3] = {0.0, 0.0, turn_rate};
        double gi[3], ai[3];
        compute_ideal_imu(lat_true, alt_true, v_true, a_true, q_true, omega_nb_b, gi, ai);

        double rm, rn;
        geo_wgs84_radii(lat_true, &rm, &rn);
        lat_true += v_true[0] / (rm + alt_true) * dt;
        lon_true += v_true[1] / ((rn + alt_true) * cos(lat_true)) * dt;

        double g_std = cfg.gyro_noise_rad_s_sqrthz / sqrt(dt);
        double a_std = cfg.accel_noise_m_s2_sqrthz / sqrt(dt);
        IRU_ImuSample imu = {.timestamp_us = t_us, .mode = IRU_IMU_MODE_RATE, .dt_s = dt};
        for (int i = 0; i < 3; ++i) {
            imu.gyro[i]  = gi[i] + true_bg[i] + g_std * test_rng_normal();
            imu.accel[i] = ai[i] + true_ba[i] + a_std * test_rng_normal();
        }
        EXPECT_TRUE(iru_feed_imu(&ctx, &imu) == IRU_OK, "eskf imu ok");

        if (k <= 11'500 && k % 20 == 0) {
            constexpr double h_sig   = 1.5;
            constexpr double v_sig   = 2.0;
            constexpr double vel_sig = 0.10;
            IRU_GnssSample gps = {
                .timestamp_us = t_us,
                .valid_flags = IRU_GNSS_HAS_POS | IRU_GNSS_HAS_ALT | IRU_GNSS_HAS_VEL,
                .lat_deg = ToDegrees(lat_true) + (h_sig * test_rng_normal()) / (rm + alt_true) * (180.0 / OPENADIRU_PI),
                .lon_deg = ToDegrees(lon_true) + (h_sig * test_rng_normal()) / ((rn + alt_true) * cos(lat_true)) * (180.0 / OPENADIRU_PI),
                .alt_m = alt_true + v_sig * test_rng_normal(),
                .vel_ned = {
                    v_true[0] + vel_sig * test_rng_normal(),
                    v_true[1] + vel_sig * test_rng_normal(),
                    v_true[2] + vel_sig * test_rng_normal()
                },
                .h_acc_m = h_sig, .v_acc_m = v_sig, .vel_acc_mps = vel_sig
            };
            EXPECT_TRUE(iru_feed_gnss(&ctx, &gps) == IRU_OK, "gnss update ok");
        }

        if (k == 11'500) {
            IRU_Output out = {};
            EXPECT_TRUE(iru_get_output(&ctx, &out) == IRU_OK, "eskf output ok");
            double h_err = VincentyInvDistance(ToDegrees(lat_true), ToDegrees(lon_true),
                                               out.lat_deg, out.lon_deg);
            double yaw_err = fabs(test_angle_diff_deg(out.heading_true_deg, ToDegrees(yaw_true)));
            EXPECT_TRUE(out.status == IRU_STATUS_NAV, "status NAV");
            EXPECT_TRUE(h_err < 3.0, "ESKF horizontal err < 3m");
            EXPECT_TRUE(fabs(out.alt_m - alt_true) < 4.0, "ESKF alt err < 4m");
            EXPECT_TRUE(fabs(out.roll_deg) < 0.5, "ESKF roll err < 0.5 deg");
            EXPECT_TRUE(fabs(out.pitch_deg) < 0.5, "ESKF pitch err < 0.5 deg");
            EXPECT_TRUE(yaw_err < 1.0, "ESKF yaw converged < 1.0 deg");
            EXPECT_NEAR(out.gyro_bias[2], true_bg[2], 0.0005, "ESKF z-gyro bias converged");
        }
    }

    IRU_Output out_dr = {};
    EXPECT_TRUE(iru_get_output(&ctx, &out_dr) == IRU_OK, "dr output ok");
    EXPECT_TRUE(out_dr.status == IRU_STATUS_DEAD_RECKONING, "GNSS outage -> DEAD_RECKONING");
}

static void test_polar_overflight_wander_azimuth(void) {
    /*
     * Fly directly over the exact geographic North Pole (+90.0 deg N) along the
     * 0 deg -> 180 deg meridian at 250 m/s, verifying:
     *   1. Singularity-free Wander-Azimuth mechanization crosses 90.0000 deg N cleanly.
     *   2. Grid heading remains continuous while true heading flips 180 deg across the pole.
     *   3. 15x15 ESKF covariance stays finite and tightly bounded (zero tan(lat) blow-up).
     */
    IRU_Config cfg = {};
    iru_config_default_rlg(&cfg);

    constexpr double dt = 0.01;
    constexpr double speed = 250.0;
    constexpr double alt_m = 10'000.0;
    constexpr double start_lat_deg = 89.95; /* ~5.56 km south of North Pole */

    IRU_InitState init = {
        .lat_deg = start_lat_deg, .lon_deg = 0.0, .alt_m = alt_m,
        .vel_ned = {speed, 0.0, 0.0}, .heading_deg = 0.0
    };
    IRU_Context ctx = {};
    EXPECT_TRUE(iru_init(&ctx, &cfg, &init) == IRU_OK, "polar overflight init");

    /* Exact truth propagated in a pole-free meridian coordinate s (angle from +90N, south along 0E is negative) */
    double rm_pole, rn_pole;
    geo_wgs84_radii(ToRadians(90.0), &rm_pole, &rn_pole);
    double r_pole = rm_pole + alt_m;
    double theta = ToRadians(start_lat_deg - 90.0); /* negative south of pole on 0E, positive on 180E */

    double max_lat = -90.0;
    bool crossed_to_180 = false;
    double init_grid_hdg = 0.0;

    IRU_Output out0 = {};
    EXPECT_TRUE(iru_get_output(&ctx, &out0) == IRU_OK, "polar init output");
    init_grid_hdg = out0.grid_heading_deg;

    /* 45 s = 11.25 km -> passes straight through 90.0000N at t ~ 22.3 s onto 180E meridian */
    for (int k = 1; k <= 4'500; ++k) {
        uint64_t t_us = (uint64_t)k * 10'000ULL;
        double theta_mid = theta + 0.5 * (speed / r_pole) * dt;
        double lat_true = OPENADIRU_PI * 0.5 - fabs(theta_mid);
        double g = geo_wgs84_gravity(lat_true, alt_m);

        /*
         * Along the 0E -> 90N -> 180E great circle with aircraft nose pointing straight ahead
         * (grid heading = 0 deg):
         *   body +X points along travel (+N before pole, +S after pole)
         *   body +Y points right       (+E before pole, +W after pole)
         *   body +Z points Down
         * Earth rotation projected onto body frame:
         *   w_ie_x = +w_e * cos(lat) * (before pole ? +1 : -1) = -w_e * sin(theta)
         *   w_ie_y = 0
         *   w_ie_z = -w_e * sin(lat) = -w_e * cos(theta)
         * Transport rate along great circle: w_ew_y = -speed / r_pole, w_ew_x = w_ew_z = 0
         * Coriolis on v_b = [speed, 0, 0]: (2*w_ie + w_ew) x v_b
         *   = [0, (-2*w_e*cos(theta))*speed, -(-speed/r_pole)*speed] -> f_b = cor_acc - [0,0,g]
         */
        double sin_th = sin(theta_mid);
        double cos_th = cos(theta_mid);
        double w_ie_b[3] = {-OPENADIRU_WGS84_OMEGA_E * sin_th, 0.0, -OPENADIRU_WGS84_OMEGA_E * cos_th};
        double w_ew_b[3] = {0.0, -speed / r_pole, 0.0};
        double cor_w[3]  = {2.0 * w_ie_b[0], 2.0 * w_ie_b[1] + w_ew_b[1], 2.0 * w_ie_b[2]};
        double v_b[3]    = {speed, 0.0, 0.0};
        double cor_acc[3] = {
            cor_w[1] * v_b[2] - cor_w[2] * v_b[1],
            cor_w[2] * v_b[0] - cor_w[0] * v_b[2],
            cor_w[0] * v_b[1] - cor_w[1] * v_b[0]
        };

        IRU_ImuSample s = {
            .timestamp_us = t_us,
            .mode = IRU_IMU_MODE_RATE,
            .gyro = {w_ie_b[0] + w_ew_b[0], w_ie_b[1] + w_ew_b[1], w_ie_b[2] + w_ew_b[2]},
            .accel = {cor_acc[0], cor_acc[1], cor_acc[2] - g},
            .dt_s = dt
        };
        EXPECT_TRUE(iru_feed_imu(&ctx, &s) == IRU_OK, "polar imu ok");

        theta += (speed / r_pole) * dt;
        double lat_end = OPENADIRU_PI * 0.5 - fabs(theta);
        double lon_end = (theta <= 0.0) ? 0.0 : OPENADIRU_PI;

        /* 1 Hz GNSS aiding directly across the pole */
        if (k % 100 == 0) {
            double v_north = (theta <= 0.0) ? speed : -speed;
            IRU_GnssSample gps = {
                .timestamp_us = t_us,
                .valid_flags = IRU_GNSS_HAS_POS | IRU_GNSS_HAS_ALT | IRU_GNSS_HAS_VEL,
                .lat_deg = ToDegrees(lat_end),
                .lon_deg = ToDegrees(lon_end),
                .alt_m   = alt_m,
                .vel_ned = {v_north, 0.0, 0.0},
                .h_acc_m = 2.0, .v_acc_m = 3.0, .vel_acc_mps = 0.1
            };
            EXPECT_TRUE(iru_feed_gnss(&ctx, &gps) == IRU_OK, "polar gnss ok");
        }

        if (k % 25 == 0) {
            IRU_Output snap = {};
            EXPECT_TRUE(iru_get_output(&ctx, &snap) == IRU_OK, "polar snap ok");
            if (snap.lat_deg > max_lat) max_lat = snap.lat_deg;
            if (fabs(snap.lon_deg) > 170.0) crossed_to_180 = true;
            EXPECT_TRUE(isfinite(snap.pos_h_sigma_m) && snap.pos_h_sigma_m < 25.0,
                        "polar ESKF pos covariance stays bounded");
            EXPECT_TRUE(isfinite(snap.heading_sigma_deg) && snap.heading_sigma_deg < 3.0,
                        "polar ESKF heading covariance stays bounded (no tan_lat blow-up)");
        }
    }

    IRU_Output out = {};
    EXPECT_TRUE(iru_get_output(&ctx, &out) == IRU_OK, "polar final output");
    double final_lat_true = ToDegrees(OPENADIRU_PI * 0.5 - fabs(theta));
    double final_lon_true = 180.0;
    double err_m = VincentyInvDistance(final_lat_true, final_lon_true, out.lat_deg, out.lon_deg);

    EXPECT_TRUE(max_lat > 89.99, "crossed directly over North Pole (>89.99 N)");
    EXPECT_TRUE(crossed_to_180, "emerged cleanly on opposite 180E meridian");
    EXPECT_TRUE(err_m < 5.0, "polar overflight final position error < 5 m");
    EXPECT_NEAR(test_angle_diff_deg(out.heading_true_deg, 180.0), 0.0, 0.1,
                "true heading flipped cleanly to 180 deg South after North Pole");
    EXPECT_NEAR(test_angle_diff_deg(out.grid_heading_deg, init_grid_hdg), 0.0, 0.1,
                "grid heading stayed continuous across North Pole");
}

static void test_coning_and_sculling_compensation(void) {
    /*
     * Classic analytical coning benchmark:
     * Body undergoes pure 2-axis orthogonal angular oscillation:
     *   phi(t) = [A * sin(W*t), A * cos(W*t), 0] (in small-angle limit)
     * Exact angular rate in body frame producing pure coning at cone half-angle A:
     *   w_x = -A * W * sin(W*t), w_y = A * W * cos(W*t), w_z = 0
     * Wait: with zero z-gyro input, the true z-attitude drifts at the coning rate
     *   psi_dot_true = +0.5 * A^2 * W (to O(A^4)).
     * Integrate exact analytical dtheta over each step and compare Savage two-sample
     * coning-compensated IRU against exact reference quaternion from fine RK4 integration.
     */
    constexpr double A = 0.08; /* ~4.6 deg cone half-angle */
    constexpr double W = 2.0 * OPENADIRU_PI * 4.0; /* 4 Hz vibration */
    constexpr double dt = 0.01; /* 100 Hz IMU */
    constexpr int steps = 200; /* 2.0 s = 8 full coning cycles */

    IRU_Config cfg = {};
    iru_config_default_rlg(&cfg);
    IRU_InitState init = {.lat_deg = 0.0, .lon_deg = 0.0, .alt_m = 0.0};
    IRU_Context ctx = {};
    EXPECT_TRUE(iru_init(&ctx, &cfg, &init) == IRU_OK, "coning init");

    /* Exact reference attitude integrated with 100 sub-steps per IMU sample (10 kHz) */
    double q_ref[4] = {1.0, 0.0, 0.0, 0.0};
    double v_ref_z = 0.0;
    double g = geo_wgs84_gravity(0.0, 0.0);
    constexpr double scul_amp = 4.0; /* m/s^2 in-quadrature linear vibration */

    for (int k = 0; k < steps; ++k) {
        double t0 = k * dt;
        double dtheta[3] = {0.0, 0.0, 0.0};
        double dv[3]     = {0.0, 0.0, 0.0};
        constexpr int sub = 100;
        double sub_dt = dt / (double)sub;

        for (int s = 0; s < sub; ++s) {
            double tm = t0 + (s + 0.5) * sub_dt;
            /* Body-frame coning rate + Earth rate compensation so nav frame stays static */
            double wx =  A * W * cos(W * tm);
            double wy =  A * W * sin(W * tm);
            double wz =  0.0;

            /* Exact reference quaternion propagation (inertial = nav since Earth rate added below) */
            double dphi_sub[3] = {wx * sub_dt, wy * sub_dt, wz * sub_dt};
            double dq_sub[4], q_next[4];
            geo_quat_from_rotvec(dphi_sub, dq_sub);
            geo_quat_mul(q_ref, dq_sub, q_next);
            geo_quat_normalize(q_next);

            /* Orthogonal linear vibration along body X in phase with wy -> sculling along Z */
            double C_ref[3][3];
            geo_quat_to_dcm(q_ref, C_ref);
            /* Cancel gravity in body frame + add oscillatory x-accel */
            double fx = -C_ref[2][0] * g + scul_amp * sin(W * tm);
            double fy = -C_ref[2][1] * g;
            double fz = -C_ref[2][2] * g;
            double f_n_z = C_ref[2][0] * fx + C_ref[2][1] * fy + C_ref[2][2] * fz + g;
            v_ref_z += f_n_z * sub_dt;

            /* Add Earth rotation projected into body frame for IRU feed */
            double wie_b[3] = {
                C_ref[0][0] * OPENADIRU_WGS84_OMEGA_E,
                C_ref[0][1] * OPENADIRU_WGS84_OMEGA_E,
                C_ref[0][2] * OPENADIRU_WGS84_OMEGA_E
            };
            dtheta[0] += (wx + wie_b[0]) * sub_dt;
            dtheta[1] += (wy + wie_b[1]) * sub_dt;
            dtheta[2] += (wz + wie_b[2]) * sub_dt;
            dv[0]     += fx * sub_dt;
            dv[1]     += fy * sub_dt;
            dv[2]     += fz * sub_dt;

            memcpy(q_ref, q_next, sizeof(q_ref));
        }

        IRU_ImuSample sample = {
            .timestamp_us = (uint64_t)(k + 1) * 10'000ULL,
            .mode = IRU_IMU_MODE_DELTA,
            .gyro = {dtheta[0], dtheta[1], dtheta[2]},
            .accel = {dv[0], dv[1], dv[2]},
            .dt_s = dt
        };
        EXPECT_TRUE(iru_feed_imu(&ctx, &sample) == IRU_OK, "coning/sculling feed");
    }

    double r_ref, p_ref, y_ref;
    geo_quat_to_euler(q_ref, &r_ref, &p_ref, &y_ref);
    IRU_Output out = {};
    EXPECT_TRUE(iru_get_output(&ctx, &out) == IRU_OK, "coning/sculling output");

    /*
     * Without coning compensation, 8 cycles of A=0.08 rad accumulates ~9.2 deg of yaw error!
     * With Savage two-sample coning compensation, yaw error is suppressed to < 0.05 deg.
     */
    double yaw_err_deg = fabs(test_angle_diff_deg(out.heading_true_deg, ToDegrees(y_ref)));
    EXPECT_TRUE(fabs(ToDegrees(y_ref)) > 5.0, "coning benchmark induces significant true yaw (>5 deg)");
    EXPECT_TRUE(yaw_err_deg < 0.05, "Savage two-sample coning suppresses yaw error < 0.05 deg");
    EXPECT_NEAR(out.vel_ned[2], v_ref_z, 0.03, "Savage rotational+sculling tracks vertical velocity");
}

static void test_gnss_lever_arm_compensation(void) {
    /*
     * 3.5 m forward, -1.2 m left, -1.5 m up fuselage lever arm during 3 deg/s banked turn.
     * GNSS reports the antenna position & velocity; IRU must track the IMU center accurately.
     */
    IRU_Config cfg = {};
    iru_config_default_rlg(&cfg);
    cfg.gnss_lever_arm_b[0] =  3.5;
    cfg.gnss_lever_arm_b[1] = -1.2;
    cfg.gnss_lever_arm_b[2] = -1.5;

    constexpr double dt = 0.01;
    constexpr double vh = 90.0;
    constexpr double yaw_rate = 3.0 * (OPENADIRU_PI / 180.0);
    constexpr double roll_rad = 25.0 * (OPENADIRU_PI / 180.0);

    double lat = ToRadians(35.0), lon = ToRadians(120.0), alt = 3'000.0, yaw = 0.0;
    IRU_InitState init = {
        .lat_deg = 35.0, .lon_deg = 120.0, .alt_m = alt,
        .vel_ned = {vh, 0.0, 0.0},
        .roll_deg = 25.0, .pitch_deg = 0.0, .heading_deg = 0.0
    };
    IRU_Context ctx = {};
    EXPECT_TRUE(iru_init(&ctx, &cfg, &init) == IRU_OK, "lever arm init");

    double omega_nb_b[3] = {0.0, sin(roll_rad) * yaw_rate, cos(roll_rad) * yaw_rate};

    for (int k = 1; k <= 6'000; ++k) {
        uint64_t t_us = (uint64_t)k * 10'000ULL;
        double yaw_mid = yaw + 0.5 * yaw_rate * dt;
        double q_mid[4];
        geo_euler_to_quat(roll_rad, 0.0, yaw_mid, q_mid);

        double v_mid[3] = {vh * cos(yaw_mid), vh * sin(yaw_mid), 0.0};
        double a_mid[3] = {-vh * yaw_rate * sin(yaw_mid), vh * yaw_rate * cos(yaw_mid), 0.0};
        double gb[3], ab[3];
        compute_ideal_imu(lat, alt, v_mid, a_mid, q_mid, omega_nb_b, gb, ab);

        IRU_ImuSample s = {
            .timestamp_us = t_us, .mode = IRU_IMU_MODE_RATE,
            .gyro = {gb[0], gb[1], gb[2]}, .accel = {ab[0], ab[1], ab[2]}, .dt_s = dt
        };
        EXPECT_TRUE(iru_feed_imu(&ctx, &s) == IRU_OK, "lever arm imu");

        double rm, rn;
        geo_wgs84_radii(lat, &rm, &rn);
        lat += v_mid[0] / (rm + alt) * dt;
        lon = geo_wrap_rad_pi(lon + v_mid[1] / ((rn + alt) * cos(lat)) * dt);
        yaw += yaw_rate * dt;

        if (k % 50 == 0) {
            double q_end[4], C_bn[3][3];
            geo_euler_to_quat(roll_rad, 0.0, yaw, q_end);
            geo_quat_to_dcm(q_end, C_bn);

            double lb[3] = {cfg.gnss_lever_arm_b[0], cfg.gnss_lever_arm_b[1], cfg.gnss_lever_arm_b[2]};
            double l_n[3] = {
                C_bn[0][0] * lb[0] + C_bn[0][1] * lb[1] + C_bn[0][2] * lb[2],
                C_bn[1][0] * lb[0] + C_bn[1][1] * lb[1] + C_bn[1][2] * lb[2],
                C_bn[2][0] * lb[0] + C_bn[2][1] * lb[1] + C_bn[2][2] * lb[2]
            };

            /* Antenna velocity = v_imu + C_bn * (omega_eb_b x l_b) */
            double omega_en_n[3] = {
                vh * sin(yaw) / (rn + alt),
                -vh * cos(yaw) / (rm + alt),
                -(vh * sin(yaw) * tan(lat)) / (rn + alt)
            };
            double omega_eb_b[3];
            for (int i = 0; i < 3; ++i) {
                double wen_b = C_bn[0][i] * omega_en_n[0] + C_bn[1][i] * omega_en_n[1] + C_bn[2][i] * omega_en_n[2];
                omega_eb_b[i] = omega_nb_b[i] + wen_b;
            }
            double wxl[3] = {
                omega_eb_b[1] * lb[2] - omega_eb_b[2] * lb[1],
                omega_eb_b[2] * lb[0] - omega_eb_b[0] * lb[2],
                omega_eb_b[0] * lb[1] - omega_eb_b[1] * lb[0]
            };
            double v_lev_n[3] = {
                C_bn[0][0] * wxl[0] + C_bn[0][1] * wxl[1] + C_bn[0][2] * wxl[2],
                C_bn[1][0] * wxl[0] + C_bn[1][1] * wxl[1] + C_bn[1][2] * wxl[2],
                C_bn[2][0] * wxl[0] + C_bn[2][1] * wxl[1] + C_bn[2][2] * wxl[2]
            };

            IRU_GnssSample gps = {
                .timestamp_us = t_us,
                .valid_flags = IRU_GNSS_HAS_POS | IRU_GNSS_HAS_ALT | IRU_GNSS_HAS_VEL,
                .lat_deg = ToDegrees(lat + l_n[0] / (rm + alt)),
                .lon_deg = ToDegrees(lon + l_n[1] / ((rn + alt) * cos(lat))),
                .alt_m   = alt - l_n[2],
                .vel_ned = {vh * cos(yaw) + v_lev_n[0], vh * sin(yaw) + v_lev_n[1], v_lev_n[2]},
                .h_acc_m = 0.25, .v_acc_m = 0.25, .vel_acc_mps = 0.05
            };
            EXPECT_TRUE(iru_feed_gnss(&ctx, &gps) == IRU_OK, "lever arm gnss ok");
        }
    }

    IRU_Output out = {};
    EXPECT_TRUE(iru_get_output(&ctx, &out) == IRU_OK, "lever arm output");
    double imu_pos_err = VincentyInvDistance(ToDegrees(lat), ToDegrees(lon), out.lat_deg, out.lon_deg);
    EXPECT_TRUE(imu_pos_err < 0.5, "lever-arm compensated IMU horizontal error < 0.5 m");
    EXPECT_NEAR(out.alt_m, alt, 0.3, "lever-arm compensated IMU altitude accurate");
    EXPECT_NEAR(out.vel_ned[0], vh * cos(yaw), 0.1, "lever-arm compensated vn accurate");
    EXPECT_NEAR(out.vel_ned[1], vh * sin(yaw), 0.1, "lever-arm compensated ve accurate");
}

static void test_safe_gnss_reacquisition_and_bias_preservation(void) {
    /*
     * Verify:
     *   1. Erratic jamming/multipath GNSS jumps NEVER trigger reacquisition and preserve biases.
     *   2. Kinematically consistent GNSS after real INS divergence triggers Tier-1 reacquisition
     *      on the configured streak threshold WITHOUT wiping converged accel/gyro biases.
     */
    IRU_Config cfg = {};
    iru_config_default_mems(&cfg);
    cfg.innovation_gate_sigma   = 4.5;
    cfg.gnss_reacq_reject_count = 6u;
    cfg.gnss_reacq_reset_biases = false;

    IRU_InitState init = {
        .lat_deg = 30.0, .lon_deg = 120.0, .alt_m = 1'000.0,
        .vel_ned = {0.0, 60.0, 0.0}, .heading_deg = 90.0
    };
    IRU_Context ctx = {};
    EXPECT_TRUE(iru_init(&ctx, &cfg, &init) == IRU_OK, "reacq init");

    /* Seed realistic converged MEMS biases */
    ctx.accel_bias[0] =  0.12;
    ctx.accel_bias[1] = -0.09;
    ctx.accel_bias[2] =  0.10;
    ctx.gyro_bias[0]  =  0.0015;
    ctx.gyro_bias[1]  = -0.0012;
    ctx.gyro_bias[2]  =  0.0020;

    /* 1. Feed 8 erratic jumping multipath/jamming fixes -> must all be rejected, biases untouched */
    for (int k = 1; k <= 8; ++k) {
        double jump = (k % 2 == 0) ? 0.015 : -0.015; /* ~1.6 km alternating jump */
        IRU_GnssSample jam = {
            .timestamp_us = (uint64_t)k * 1'000'000ULL,
            .valid_flags = IRU_GNSS_HAS_POS | IRU_GNSS_HAS_VEL,
            .lat_deg = 30.0 + jump, .lon_deg = 120.0 - jump,
            .vel_ned = {35.0 * ((k % 2 == 0) ? 1.0 : -1.0), 10.0, 0.0},
            .h_acc_m = 2.0, .vel_acc_mps = 0.2
        };
        EXPECT_TRUE(iru_feed_gnss(&ctx, &jam) == IRU_ERR_OUTLIER_REJECTED,
                    "erratic multipath jumps rejected without triggering reacq");
    }
    EXPECT_NEAR(ctx.accel_bias[0], 0.12, 1e-12, "accel bias preserved during multipath");
    EXPECT_NEAR(ctx.gyro_bias[2], 0.0020, 1e-12, "gyro bias preserved during multipath");

    /* 2. Feed 6 kinematically self-consistent GNSS fixes offset by 1 km & 20 m/s (true INS divergence) */
    double rm, rn;
    geo_wgs84_radii(ToRadians(30.0), &rm, &rn);
    double true_lat = ToRadians(30.0) + 1'000.0 / (rm + 1'000.0);
    double true_lon = ToRadians(120.0);
    double true_ve  = 80.0; /* 20 m/s offset from INS 60 m/s */

    for (int k = 1; k <= 6; ++k) {
        uint64_t t_us = (uint64_t)(10 + k) * 1'000'000ULL;
        true_lon += true_ve / ((rn + 1'000.0) * cos(true_lat)) * 1.0;
        IRU_GnssSample consistent = {
            .timestamp_us = t_us,
            .valid_flags = IRU_GNSS_HAS_POS | IRU_GNSS_HAS_VEL,
            .lat_deg = ToDegrees(true_lat),
            .lon_deg = ToDegrees(true_lon),
            .vel_ned = {0.0, true_ve, 0.0},
            .h_acc_m = 2.0, .vel_acc_mps = 0.2
        };
        int rc = iru_feed_gnss(&ctx, &consistent);
        if (k < 6) {
            EXPECT_TRUE(rc == IRU_ERR_OUTLIER_REJECTED, "pre-threshold consistent fix gated");
        } else {
            EXPECT_TRUE(rc == IRU_OK, "6th consistent fix triggers Tier-1 reacquisition");
        }
    }

    IRU_Output out = {};
    EXPECT_TRUE(iru_get_output(&ctx, &out) == IRU_OK, "reacq output");
    double post_err = VincentyInvDistance(ToDegrees(true_lat), ToDegrees(true_lon),
                                          out.lat_deg, out.lon_deg);
    EXPECT_TRUE(post_err < 10.0, "Tier-1 reacquisition relocked horizontal position");
    EXPECT_NEAR(out.vel_ned[1], true_ve, 1.0, "Tier-1 reacquisition relocked velocity");
    EXPECT_NEAR(out.accel_bias[0], 0.12, 0.02, "Tier-1 reacquisition preserved accel bias");
    EXPECT_NEAR(out.gyro_bias[2], 0.0020, 0.0005, "Tier-1 reacquisition preserved gyro bias");
}

static void test_static_self_alignment(void) {
    /* 1. RLG/FOG 2-stage Gyrocompassing + ZUPT Fine Alignment (with boarding/wind rock in Stage 2) */
    {
        IRU_Config cfg = {};
        iru_config_default_rlg(&cfg);

        constexpr double true_lat = 40.0;
        constexpr double true_lon = 116.4;
        constexpr double true_alt = 45.0;
        constexpr double true_roll  =  6.5;
        constexpr double true_pitch = -4.2;
        constexpr double true_hdg   = 237.8;
        constexpr double dt = 0.01;

        IRU_AlignConfig acfg = {};
        iru_align_config_default(&acfg, IRU_ALIGN_GYROCOMPASS);
        acfg.lat_deg = true_lat;
        acfg.lon_deg = true_lon;
        acfg.alt_m   = true_alt;
        acfg.coarse_duration_s = 10.0;
        acfg.fine_duration_s   = 60.0;

        IRU_Context ctx = {};
        EXPECT_TRUE(iru_align_init(&ctx, &cfg, &acfg) == IRU_OK, "rlg align init ok");
        EXPECT_TRUE(ctx.status == IRU_STATUS_ALIGNING, "status is ALIGNING");

        double q_base[4], zero[3] = {};
        geo_euler_to_quat(ToRadians(true_roll), ToRadians(true_pitch), ToRadians(true_hdg), q_base);

        double g_std = cfg.gyro_noise_rad_s_sqrthz / sqrt(dt);
        double a_std = cfg.accel_noise_m_s2_sqrthz / sqrt(dt);
        double post_coarse_hdg_sig = 0.0;
        bool saw_fine = false;

        for (int k = 1; k <= 7'000; ++k) {
            double t = k * dt;
            uint64_t t_us = (uint64_t)k * 10'000ULL;

            /* Gentle +/-0.25 deg roll/pitch wind buffeting during Stage 2 fine alignment */
            double r_t = ToRadians(true_roll);
            double p_t = ToRadians(true_pitch);
            double r_dot = 0.0, p_dot = 0.0;
            if (k > 1'000) {
                double w_rock = 2.0 * OPENADIRU_PI * 0.4;
                double amp = ToRadians(0.25);
                r_t   += amp * sin(w_rock * (t - 10.0));
                r_dot  = amp * w_rock * cos(w_rock * (t - 10.0));
                p_t   += 0.6 * amp * sin(0.7 * w_rock * (t - 10.0));
                p_dot  = 0.6 * amp * 0.7 * w_rock * cos(0.7 * w_rock * (t - 10.0));
            }
            double q_now[4];
            geo_euler_to_quat(r_t, p_t, ToRadians(true_hdg), q_now);
            double omega_nb_b[3] = {r_dot, p_dot * cos(r_t), -p_dot * sin(r_t)};

            double gb[3], ab[3];
            compute_ideal_imu(ToRadians(true_lat), true_alt, zero, zero, q_now, omega_nb_b, gb, ab);

            IRU_ImuSample s = {
                .timestamp_us = t_us,
                .mode = (k % 2 == 0) ? IRU_IMU_MODE_DELTA : IRU_IMU_MODE_RATE,
                .dt_s = dt
            };
            double scale = (s.mode == IRU_IMU_MODE_DELTA) ? dt : 1.0;
            for (int i = 0; i < 3; ++i) {
                s.gyro[i]  = (gb[i] + g_std * test_rng_normal()) * scale;
                s.accel[i] = (ab[i] + a_std * test_rng_normal()) * scale;
            }
            EXPECT_TRUE(iru_align_feed_imu(&ctx, &s) == IRU_OK, "rlg align feed ok");

            if (k == 1'000) {
                IRU_AlignStatus st = {};
                EXPECT_TRUE(iru_align_get_status(&ctx, &st) == IRU_OK, "post-coarse status ok");
                EXPECT_TRUE(st.stage == IRU_ALIGN_STAGE_FINE, "transitioned to FINE stage");
                EXPECT_TRUE(st.has_estimated_lat && !st.lat_mismatch, "lat cross-check passed");
                EXPECT_NEAR(st.estimated_lat_deg, true_lat, 1.5, "inferred latitude within 4-sigma of 10s ARW floor");
                post_coarse_hdg_sig = st.heading_sigma_deg;
                saw_fine = true;
            }
        }

        IRU_AlignStatus st_end = {};
        IRU_Output out = {};
        EXPECT_TRUE(saw_fine, "entered fine ZUPT stage");
        EXPECT_TRUE(iru_align_get_status(&ctx, &st_end) == IRU_OK, "final align status ok");
        EXPECT_TRUE(st_end.stage == IRU_ALIGN_STAGE_COMPLETE, "alignment complete");
        EXPECT_NEAR(st_end.progress, 1.0, 1e-9, "progress == 1.0");
        EXPECT_TRUE(st_end.heading_sigma_deg < post_coarse_hdg_sig, "ZUPT fine alignment tightened heading sigma");

        EXPECT_TRUE(iru_get_output(&ctx, &out) == IRU_OK, "post-align nav output ok");
        EXPECT_TRUE(out.status == IRU_STATUS_NAV, "auto-transitioned to NAV");
        /* Final instant of rock is at t=70 -> sin(0.4*2pi*60)=0, sin(0.28*2pi*60)~0 */
        EXPECT_NEAR(out.roll_deg, true_roll, 0.35, "aligned roll accurate");
        EXPECT_NEAR(out.pitch_deg, true_pitch, 0.25, "aligned pitch accurate");
        EXPECT_NEAR(test_angle_diff_deg(out.heading_true_deg, true_hdg), 0.0, 0.8,
                    "gyrocompass + ZUPT true heading accurate under 10s+60s noise & wind rock");
        EXPECT_NEAR(out.lat_deg, true_lat, 1e-7, "station lat anchored");
        EXPECT_NEAR(out.lon_deg, true_lon, 1e-7, "station lon anchored");
        EXPECT_NEAR(out.ground_speed_mps, 0.0, 1e-9, "zero initial ground speed");
    }

    /* 2. Authentic CHECK IRS POS: entered latitude disagrees with Earth-rate/gravity angle */
    {
        IRU_Config cfg = {};
        iru_config_default_rlg(&cfg);

        IRU_AlignConfig acfg = {};
        iru_align_config_default(&acfg, IRU_ALIGN_GYROCOMPASS);
        acfg.lat_deg = 46.0; /* Pilot mis-entered 46N while aircraft is actually at 40N */
        acfg.lon_deg = 116.4;
        acfg.alt_m   = 0.0;
        acfg.coarse_duration_s = 2.0;
        acfg.fine_duration_s   = 0.0;
        acfg.max_lat_mismatch_deg = 3.0;

        IRU_Context ctx = {};
        EXPECT_TRUE(iru_align_init(&ctx, &cfg, &acfg) == IRU_OK, "mismatch align init ok");

        double q_true[4], zero[3] = {}, gb[3], ab[3];
        geo_euler_to_quat(0.0, 0.0, ToRadians(115.0), q_true);
        compute_ideal_imu(ToRadians(40.0), 0.0, zero, zero, q_true, zero, gb, ab);

        int last_rc = IRU_OK;
        for (int k = 1; k <= 200; ++k) {
            IRU_ImuSample s = {
                .timestamp_us = (uint64_t)k * 10'000ULL, .mode = IRU_IMU_MODE_RATE,
                .gyro = {gb[0], gb[1], gb[2]}, .accel = {ab[0], ab[1], ab[2]}, .dt_s = 0.01
            };
            last_rc = iru_align_feed_imu(&ctx, &s);
        }
        EXPECT_TRUE(last_rc == IRU_ERR_LAT_MISMATCH, "wrong entered latitude triggers IRU_ERR_LAT_MISMATCH");
        EXPECT_TRUE(ctx.status == IRU_STATUS_ALIGNING, "latitude mismatch blocks transition to NAV");

        IRU_AlignStatus st = {};
        EXPECT_TRUE(iru_align_get_status(&ctx, &st) == IRU_OK, "mismatch status ok");
        EXPECT_TRUE(st.lat_mismatch && st.has_estimated_lat, "lat_mismatch flag set");
        EXPECT_NEAR(st.estimated_lat_deg, 40.0, 0.2, "estimated latitude reveals true 40N");
        EXPECT_NEAR(st.lat_residual_deg, -6.0, 0.2, "latitude residual ~ -6 deg");
    }

    /* 3. High-latitude gyrocompassing ceiling & excess tarmac motion restart */
    {
        IRU_Config cfg = {};
        iru_config_default_rlg(&cfg);

        IRU_AlignConfig polar_cfg = {};
        iru_align_config_default(&polar_cfg, IRU_ALIGN_GYROCOMPASS);
        polar_cfg.lat_deg = 85.0;
        IRU_Context ctx = {};
        EXPECT_TRUE(iru_align_init(&ctx, &cfg, &polar_cfg) == IRU_ERR_HIGH_LATITUDE,
                    "high-latitude pure gyrocompassing rejected");

        /* Motion restart during coarse stage, then clean recovery in Southern Hemisphere (-33.9S) */
        IRU_AlignConfig syd_cfg = {};
        iru_align_config_default(&syd_cfg, IRU_ALIGN_GYROCOMPASS);
        syd_cfg.lat_deg = -33.9;
        syd_cfg.lon_deg = 151.2;
        syd_cfg.coarse_duration_s = 2.0;
        syd_cfg.fine_duration_s   = 0.0;
        EXPECT_TRUE(iru_align_init(&ctx, &cfg, &syd_cfg) == IRU_OK, "sydney align init ok");

        double q_syd[4], zero[3] = {}, gb[3], ab[3];
        geo_euler_to_quat(ToRadians(-2.0), ToRadians(3.0), ToRadians(312.0), q_syd);
        compute_ideal_imu(ToRadians(-33.9), 0.0, zero, zero, q_syd, zero, gb, ab);

        /* 1.0 s calm, then pushback bump -> resets coarse timer, then 2.0 s calm -> succeeds */
        for (int k = 1; k <= 100; ++k) {
            IRU_ImuSample s = {
                .timestamp_us = (uint64_t)k * 10'000ULL, .mode = IRU_IMU_MODE_RATE,
                .gyro = {gb[0], gb[1], gb[2]}, .accel = {ab[0], ab[1], ab[2]}, .dt_s = 0.01
            };
            EXPECT_TRUE(iru_align_feed_imu(&ctx, &s) == IRU_OK, "pre-bump calm ok");
        }
        IRU_ImuSample bump = {
            .timestamp_us = 1'010'000ULL, .mode = IRU_IMU_MODE_RATE,
            .gyro = {0.0, 0.0, 0.20}, .accel = {ab[0], ab[1], ab[2]}, .dt_s = 0.01
        };
        EXPECT_TRUE(iru_align_feed_imu(&ctx, &bump) == IRU_ERR_MOTION_DETECTED, "pushback bump detected");

        for (int k = 102; k <= 301; ++k) {
            IRU_ImuSample s = {
                .timestamp_us = (uint64_t)k * 10'000ULL, .mode = IRU_IMU_MODE_RATE,
                .gyro = {gb[0], gb[1], gb[2]}, .accel = {ab[0], ab[1], ab[2]}, .dt_s = 0.01
            };
            EXPECT_TRUE(iru_align_feed_imu(&ctx, &s) == IRU_OK, "post-bump calm ok");
        }
        IRU_AlignStatus st_syd = {};
        EXPECT_TRUE(iru_align_get_status(&ctx, &st_syd) == IRU_OK, "sydney status ok");
        EXPECT_TRUE(st_syd.stage == IRU_ALIGN_STAGE_COMPLETE && ctx.status == IRU_STATUS_NAV,
                    "recovered cleanly after motion restart");
        EXPECT_TRUE(st_syd.motion_restarts == 1u, "recorded 1 motion restart");
        EXPECT_NEAR(st_syd.estimated_lat_deg, -33.9, 0.1, "southern hemisphere latitude inferred");
        EXPECT_NEAR(test_angle_diff_deg(st_syd.heading_true_deg, 312.0), 0.0, 0.1,
                    "southern hemisphere true heading accurate");
    }

    /* 4. MEMS Leveling + WMM Magnetometer Alignment (large gyro bias >> Earth rate) */
    {
        IRU_Config cfg = {};
        iru_config_default_mems(&cfg);

        constexpr double lat = 34.0;
        constexpr double lon = -118.4;
        constexpr double alt = 38.0;
        constexpr double true_roll  = -3.5;
        constexpr double true_pitch =  2.8;
        constexpr double true_hdg   = 142.0;
        constexpr double dt = 0.01;

        IRU_AlignConfig acfg = {};
        iru_align_config_default(&acfg, IRU_ALIGN_MAG);
        acfg.lat_deg = lat;
        acfg.lon_deg = lon;
        acfg.alt_m   = alt;
        acfg.coarse_duration_s = 4.0;
        acfg.fine_duration_s   = 10.0;

        IRU_Context ctx = {};
        EXPECT_TRUE(iru_align_init(&ctx, &cfg, &acfg) == IRU_OK, "mems align init ok");

        double q_true[4], zero[3] = {}, gb[3], ab[3];
        geo_euler_to_quat(ToRadians(true_roll), ToRadians(true_pitch), ToRadians(true_hdg), q_true);
        compute_ideal_imu(ToRadians(lat), alt, zero, zero, q_true, zero, gb, ab);

        /* Realistic MEMS gyro bias ~100x larger than Earth rotation */
        constexpr double mems_bg[3] = {0.0020, -0.0015, 0.0018};
        double mag_hdg = iru_get_magnetic_heading(lon, lat, true_hdg);

        for (int k = 1; k <= 1'400; ++k) {
            uint64_t t_us = (uint64_t)k * 10'000ULL;
            IRU_ImuSample s = {
                .timestamp_us = t_us, .mode = IRU_IMU_MODE_RATE, .dt_s = dt,
                .gyro = {
                    gb[0] + mems_bg[0] + 0.003 * test_rng_normal(),
                    gb[1] + mems_bg[1] + 0.003 * test_rng_normal(),
                    gb[2] + mems_bg[2] + 0.003 * test_rng_normal()
                },
                .accel = {
                    ab[0] + 0.03 * test_rng_normal(),
                    ab[1] + 0.03 * test_rng_normal(),
                    ab[2] + 0.03 * test_rng_normal()
                }
            };
            EXPECT_TRUE(iru_align_feed_imu(&ctx, &s) == IRU_OK, "mems align imu ok");
            if (k % 20 == 0) {
                IRU_MagSample m = {
                    .timestamp_us = t_us,
                    .heading_mag_deg = geo_wrap_deg_360(mag_hdg + 0.5 * test_rng_normal()),
                    .heading_acc_deg = 1.5
                };
                EXPECT_TRUE(iru_align_feed_mag(&ctx, &m) == IRU_OK, "mems align mag ok");
            }
        }

        IRU_Output out = {};
        EXPECT_TRUE(iru_get_output(&ctx, &out) == IRU_OK, "mems aligned output ok");
        EXPECT_TRUE(out.status == IRU_STATUS_NAV, "mems transitioned to NAV");
        EXPECT_NEAR(out.roll_deg, true_roll, 0.5, "mems aligned roll < 0.5 deg");
        EXPECT_NEAR(out.pitch_deg, true_pitch, 0.5, "mems aligned pitch < 0.5 deg");
        EXPECT_NEAR(test_angle_diff_deg(out.heading_true_deg, true_hdg), 0.0, 1.5,
                    "mems aligned heading via WMM mag < 1.5 deg");
    }
}

int main(void) {
    test_geo_and_defensive_errors();
    test_stationary_and_transport_rate();
    test_3d_banked_climbing_turn();
    test_antimeridian_track_gate_mag_and_baro();
    test_eskf_gnss_fusion();
    test_polar_overflight_wander_azimuth();
    test_coning_and_sculling_compensation();
    test_gnss_lever_arm_compensation();
    test_safe_gnss_reacquisition_and_bias_preservation();
    test_static_self_alignment();
    return test_finish("test_iru");
}
