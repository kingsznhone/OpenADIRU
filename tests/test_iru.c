//===-- tests/test_iru.c - Geo, Strapdown INS & 15-state ESKF ---*- C23 -*-===//

#include "openadiru/geo.h"
#include "openadiru/iru.h"
#include "openadiru/vincenty.h"
#include "test_common.h"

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
            constexpr double h_sig = 1.5, v_sig = 2.0, vel_sig = 0.10;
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

int main(void) {
    test_geo_and_defensive_errors();
    test_stationary_and_transport_rate();
    test_3d_banked_climbing_turn();
    test_antimeridian_track_gate_mag_and_baro();
    test_eskf_gnss_fusion();
    return test_finish("test_iru");
}
