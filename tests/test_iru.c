//===-- tests/test_iru.c - Geo, Strapdown INS & 15-state ESKF ---*- C17 -*-===//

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

static void test_quat_euler_roundtrip(void) {
    double cases[4][3] = {
        {0.0, 0.0, 0.0},
        {15.5, -8.2, 237.4},
        {-42.0, 25.0, 359.5},
        {120.0, 45.0, 90.0}
    };
    for (int i = 0; i < 4; ++i) {
        double q[4], r, p, y;
        geo_euler_to_quat(ToRadians(cases[i][0]), ToRadians(cases[i][1]), ToRadians(cases[i][2]), q);
        geo_quat_to_euler(q, &r, &p, &y);
        EXPECT_NEAR(test_angle_diff_deg(ToDegrees(r), cases[i][0]), 0.0, 1e-9, "roll roundtrip");
        EXPECT_NEAR(test_angle_diff_deg(ToDegrees(p), cases[i][1]), 0.0, 1e-9, "pitch roundtrip");
        EXPECT_NEAR(test_angle_diff_deg(ToDegrees(y), cases[i][2]), 0.0, 1e-9, "yaw roundtrip");
    }
}

static void test_stationary_earth_rate(void) {
    IRU_Config cfg;
    iru_config_default_rlg(&cfg);

    IRU_InitState init = {
        .timestamp_us = 0,
        .lat_deg = 40.0, .lon_deg = 116.0, .alt_m = 50.0,
        .vel_ned = {0.0, 0.0, 0.0},
        .roll_deg = 5.0, .pitch_deg = 3.0, .heading_deg = 127.0,
        .heading_is_magnetic = false
    };
    IRU_Context ctx;
    EXPECT_TRUE(iru_init(&ctx, &cfg, &init) == IRU_OK, "iru_init ok");

    double q_true[4];
    geo_euler_to_quat(ToRadians(5.0), ToRadians(3.0), ToRadians(127.0), q_true);
    double zero[3] = {0.0, 0.0, 0.0};

    const double dt = 0.01;
    for (int k = 1; k <= 60000; ++k) {
        double gyro_b[3], accel_b[3];
        compute_ideal_imu(ToRadians(40.0), 50.0, zero, zero, q_true, zero, gyro_b, accel_b);

        IRU_ImuSample s = {
            .timestamp_us = (uint64_t)k * 10000ULL,
            .mode = (k % 2 == 0) ? IRU_IMU_MODE_DELTA : IRU_IMU_MODE_RATE,
            .dt_s = dt
        };
        double scale = (s.mode == IRU_IMU_MODE_DELTA) ? dt : 1.0;
        for (int i = 0; i < 3; ++i) {
            s.gyro[i]  = gyro_b[i] * scale;
            s.accel[i] = accel_b[i] * scale;
        }
        iru_feed_imu(&ctx, &s);
    }

    IRU_Output out;
    iru_get_output(&ctx, &out);
    EXPECT_NEAR(out.roll_deg, 5.0, 1e-4, "stationary roll");
    EXPECT_NEAR(out.pitch_deg, 3.0, 1e-4, "stationary pitch");
    EXPECT_NEAR(test_angle_diff_deg(out.heading_true_deg, 127.0), 0.0, 1e-4, "stationary heading");
    EXPECT_NEAR(out.ground_speed_mps, 0.0, 1e-4, "stationary GS");
    EXPECT_NEAR(out.alt_m, 50.0, 1e-2, "stationary alt");
    EXPECT_NEAR(VincentyInvDistance(40.0, 116.0, out.lat_deg, out.lon_deg), 0.0, 1e-2, "stationary drift");
}

static void test_transport_rate(void) {
    const double dt = 0.01;
    const int steps = 60000;

    /* 150 km due North: verifies pitch transport rate */
    {
        IRU_Config cfg;
        iru_config_default_rlg(&cfg);
        IRU_InitState init = {
            .timestamp_us = 0, .lat_deg = 30.0, .lon_deg = 120.0, .alt_m = 10000.0,
            .vel_ned = {250.0, 0.0, 0.0}, .heading_deg = 0.0
        };
        IRU_Context ctx;
        iru_init(&ctx, &cfg, &init);

        double lat_true = ToRadians(30.0);
        double v_true[3] = {250.0, 0.0, 0.0}, zero[3] = {0.0, 0.0, 0.0}, q_true[4];
        geo_euler_to_quat(0.0, 0.0, 0.0, q_true);

        for (int k = 1; k <= steps; ++k) {
            double gb[3], ab[3];
            compute_ideal_imu(lat_true, 10000.0, v_true, zero, q_true, zero, gb, ab);
            IRU_ImuSample s = {.timestamp_us = (uint64_t)k * 10000ULL, .mode = IRU_IMU_MODE_RATE,
                               .gyro = {gb[0], gb[1], gb[2]}, .accel = {ab[0], ab[1], ab[2]}, .dt_s = dt};
            iru_feed_imu(&ctx, &s);
            double rm, rn;
            geo_wgs84_radii(lat_true, &rm, &rn);
            lat_true += v_true[0] / (rm + 10000.0) * dt;
        }
        IRU_Output out;
        iru_get_output(&ctx, &out);
        EXPECT_NEAR(out.pitch_deg, 0.0, 1e-3, "northbound pitch");
        EXPECT_NEAR(out.roll_deg, 0.0, 1e-3, "northbound roll");
        EXPECT_NEAR(test_angle_diff_deg(out.heading_true_deg, 0.0), 0.0, 1e-3, "northbound heading");
        EXPECT_NEAR(out.lat_deg, ToDegrees(lat_true), 1e-4, "northbound lat");
    }

    /* 150 km due East at 45N: verifies roll + heading meridian convergence */
    {
        IRU_Config cfg;
        iru_config_default_rlg(&cfg);
        IRU_InitState init = {
            .timestamp_us = 0, .lat_deg = 45.0, .lon_deg = 100.0, .alt_m = 10000.0,
            .vel_ned = {0.0, 250.0, 0.0}, .heading_deg = 90.0
        };
        IRU_Context ctx;
        iru_init(&ctx, &cfg, &init);

        double lat_true = ToRadians(45.0), lon_true = ToRadians(100.0);
        double v_true[3] = {0.0, 250.0, 0.0}, zero[3] = {0.0, 0.0, 0.0}, q_true[4];
        geo_euler_to_quat(0.0, 0.0, ToRadians(90.0), q_true);

        for (int k = 1; k <= steps; ++k) {
            double gb[3], ab[3];
            compute_ideal_imu(lat_true, 10000.0, v_true, zero, q_true, zero, gb, ab);
            IRU_ImuSample s = {.timestamp_us = (uint64_t)k * 10000ULL, .mode = IRU_IMU_MODE_RATE,
                               .gyro = {gb[0], gb[1], gb[2]}, .accel = {ab[0], ab[1], ab[2]}, .dt_s = dt};
            iru_feed_imu(&ctx, &s);
            double rm, rn;
            geo_wgs84_radii(lat_true, &rm, &rn);
            lon_true += v_true[1] / ((rn + 10000.0) * cos(lat_true)) * dt;
        }
        IRU_Output out;
        iru_get_output(&ctx, &out);
        EXPECT_NEAR(out.pitch_deg, 0.0, 1e-3, "eastbound 45N pitch");
        EXPECT_NEAR(out.roll_deg, 0.0, 1e-3, "eastbound 45N roll");
        EXPECT_NEAR(test_angle_diff_deg(out.heading_true_deg, 90.0), 0.0, 1e-3, "eastbound 45N heading");
        EXPECT_NEAR(out.lon_deg, ToDegrees(lon_true), 1e-4, "eastbound 45N lon");
    }
}

static void test_eskf_gnss_fusion(void) {
    IRU_Config cfg;
    iru_config_default_mems(&cfg);
    cfg.init_tilt_sigma_deg = 4.0;
    cfg.init_heading_sigma_deg = 8.0;
    cfg.init_accel_bias_sigma_m_s2 = 0.25;
    cfg.init_gyro_bias_sigma_rad_s = 0.005;
    cfg.gnss_timeout_s = 3.0;

    double lat_true = ToRadians(30.0), lon_true = ToRadians(120.0), alt_true = 1000.0;
    double yaw_true = ToRadians(90.0);

    IRU_InitState init = {
        .timestamp_us = 0,
        .lat_deg = 30.0001, .lon_deg = 119.9999, .alt_m = 1012.0,
        .vel_ned = {0.5, 79.5, 0.2},
        .roll_deg = 2.0, .pitch_deg = -2.0, .heading_deg = 95.0
    };
    IRU_Context ctx;
    iru_init(&ctx, &cfg, &init);

    const double true_ba[3] = {0.12, -0.09, 0.10};
    const double true_bg[3] = {0.0015, -0.0012, 0.0020};
    const double dt = 0.01;

    for (int k = 1; k <= 12000; ++k) {
        double t = k * dt;
        uint64_t t_us = (uint64_t)k * 10000ULL;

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
        iru_feed_imu(&ctx, &imu);

        if (k <= 11500 && k % 20 == 0) {
            double h_sig = 1.5, v_sig = 2.0, vel_sig = 0.10;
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

        if (k == 11500) {
            IRU_Output out;
            iru_get_output(&ctx, &out);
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

    IRU_Output out_dr;
    iru_get_output(&ctx, &out_dr);
    EXPECT_TRUE(out_dr.status == IRU_STATUS_DEAD_RECKONING, "GNSS outage -> DEAD_RECKONING");
}

int main(void) {
    test_quat_euler_roundtrip();
    test_stationary_earth_rate();
    test_transport_rate();
    test_eskf_gnss_fusion();
    return test_finish("test_iru");
}
