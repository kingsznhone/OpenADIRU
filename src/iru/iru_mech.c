//===-- src/iru/iru_mech.c - Strapdown INS mechanization --------*- C17 -*-===//
//
// Part of the OpenADIRU Project, under the GPLv3
// See https://www.gnu.org/licenses/gpl-3.0.en.html#license-text for license information.
//
//===----------------------------------------------------------------------===//

#include "iru_internal.h"
#include <math.h>
#include <string.h>

static void vec3_cross(const double a[3], const double b[3], double out[3]) {
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

static void mat3_mul_vec(const double M[3][3], const double v[3], double out[3]) {
    out[0] = M[0][0] * v[0] + M[0][1] * v[1] + M[0][2] * v[2];
    out[1] = M[1][0] * v[0] + M[1][1] * v[1] + M[1][2] * v[2];
    out[2] = M[2][0] * v[0] + M[2][1] * v[1] + M[2][2] * v[2];
}

static void mat3_T_mul_vec(const double M[3][3], const double v[3], double out[3]) {
    out[0] = M[0][0] * v[0] + M[1][0] * v[1] + M[2][0] * v[2];
    out[1] = M[0][1] * v[0] + M[1][1] * v[1] + M[2][1] * v[2];
    out[2] = M[0][2] * v[0] + M[1][2] * v[1] + M[2][2] * v[2];
}

int iru_feed_imu(IRU_Context *ctx, const IRU_ImuSample *imu) {
    if (ctx == nullptr || imu == nullptr) return IRU_ERR_NULL_ARG;
    if (ctx->status == IRU_STATUS_UNINITIALIZED) return IRU_ERR_NOT_INITIALIZED;

    for (int i = 0; i < 3; ++i) {
        if (!isfinite(imu->gyro[i]) || !isfinite(imu->accel[i])) {
            return IRU_ERR_INVALID_DATA;
        }
    }

    double dt = imu->dt_s;
    if (dt <= 0.0) {
        if (!ctx->has_imu_time) {
            ctx->last_imu_us = imu->timestamp_us;
            ctx->has_imu_time = true;
            return IRU_OK;
        }
        if (imu->timestamp_us <= ctx->last_imu_us) {
            return IRU_ERR_INVALID_DT;
        }
        dt = (double)(imu->timestamp_us - ctx->last_imu_us) * 1.0e-6;
    }
    if (dt <= 0.0 || dt > IRU_MAX_IMU_DT_S || !isfinite(dt)) {
        return IRU_ERR_INVALID_DT;
    }
    ctx->last_imu_us = imu->timestamp_us;
    ctx->has_imu_time = true;

    double omega_meas[3], accel_meas[3];
    if (imu->mode == IRU_IMU_MODE_DELTA) {
        double inv_dt = 1.0 / dt;
        for (int i = 0; i < 3; ++i) {
            omega_meas[i] = imu->gyro[i] * inv_dt;
            accel_meas[i] = imu->accel[i] * inv_dt;
        }
    } else {
        for (int i = 0; i < 3; ++i) {
            omega_meas[i] = imu->gyro[i];
            accel_meas[i] = imu->accel[i];
        }
    }

    double omega_ib_b[3] = {
        omega_meas[0] - ctx->gyro_bias[0],
        omega_meas[1] - ctx->gyro_bias[1],
        omega_meas[2] - ctx->gyro_bias[2]
    };
    double f_b[3] = {
        accel_meas[0] - ctx->accel_bias[0],
        accel_meas[1] - ctx->accel_bias[1],
        accel_meas[2] - ctx->accel_bias[2]
    };

    double rm, rn;
    geo_wgs84_radii(ctx->lat_rad, &rm, &rn);
    double rm_h = rm + ctx->alt_m;
    double rn_h = rn + ctx->alt_m;
    double g = geo_wgs84_gravity(ctx->lat_rad, ctx->alt_m);

    double sin_lat = sin(ctx->lat_rad);
    double cos_lat = cos(ctx->lat_rad);
    if (fabs(cos_lat) < IRU_MIN_COS_LAT) {
        cos_lat = (cos_lat >= 0.0) ? IRU_MIN_COS_LAT : -IRU_MIN_COS_LAT;
    }

    double omega_ie_n[3] = {
        OPENADIRU_WGS84_OMEGA_E * cos_lat,
        0.0,
        -OPENADIRU_WGS84_OMEGA_E * sin_lat
    };
    double omega_en_n[3] = {
        ctx->vel_ned[1] / rn_h,
        -ctx->vel_ned[0] / rm_h,
        -(ctx->vel_ned[1] * sin_lat / cos_lat) / rn_h
    };
    double omega_in_n[3] = {
        omega_ie_n[0] + omega_en_n[0],
        omega_ie_n[1] + omega_en_n[1],
        omega_ie_n[2] + omega_en_n[2]
    };

    /* 1. Attitude update (body-frame delta right-multiplies q_bn) */
    double C_old[3][3], omega_in_b[3];
    geo_quat_to_dcm(ctx->q_bn, C_old);
    mat3_T_mul_vec(C_old, omega_in_n, omega_in_b);

    double phi_nb_b[3] = {
        (omega_ib_b[0] - omega_in_b[0]) * dt,
        (omega_ib_b[1] - omega_in_b[1]) * dt,
        (omega_ib_b[2] - omega_in_b[2]) * dt
    };
    double dq[4], q_new[4];
    geo_quat_from_rotvec(phi_nb_b, dq);
    geo_quat_mul(ctx->q_bn, dq, q_new);
    geo_quat_normalize(q_new);

    double C_new[3][3], C_mid[3][3];
    geo_quat_to_dcm(q_new, C_new);
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            C_mid[i][j] = 0.5 * (C_old[i][j] + C_new[i][j]);
        }
    }

    /* 2. Velocity update in NED */
    double f_n[3], cor_acc[3];
    mat3_mul_vec(C_mid, f_b, f_n);
    double cor_w[3] = {
        2.0 * omega_ie_n[0] + omega_en_n[0],
        2.0 * omega_ie_n[1] + omega_en_n[1],
        2.0 * omega_ie_n[2] + omega_en_n[2]
    };
    vec3_cross(cor_w, ctx->vel_ned, cor_acc);

    double v_old[3] = {ctx->vel_ned[0], ctx->vel_ned[1], ctx->vel_ned[2]};
    double v_new[3] = {
        v_old[0] + (f_n[0] - cor_acc[0]) * dt,
        v_old[1] + (f_n[1] - cor_acc[1]) * dt,
        v_old[2] + (f_n[2] - cor_acc[2] + g) * dt
    };

    /* 3. Geodetic position update (trapezoidal) */
    double v_mid[3] = {
        0.5 * (v_old[0] + v_new[0]),
        0.5 * (v_old[1] + v_new[1]),
        0.5 * (v_old[2] + v_new[2])
    };
    double alt_new = ctx->alt_m - v_mid[2] * dt;
    double alt_mid = 0.5 * (ctx->alt_m + alt_new);
    double lat_new = iru_clamp(ctx->lat_rad + v_mid[0] / (rm + alt_mid) * dt,
                               -89.9999 * IRU_DEG_TO_RAD, 89.9999 * IRU_DEG_TO_RAD);
    double lat_mid = 0.5 * (ctx->lat_rad + lat_new);
    double rm_mid, rn_mid;
    geo_wgs84_radii(lat_mid, &rm_mid, &rn_mid);
    double cos_lat_mid = cos(lat_mid);
    if (fabs(cos_lat_mid) < IRU_MIN_COS_LAT) {
        cos_lat_mid = (cos_lat_mid >= 0.0) ? IRU_MIN_COS_LAT : -IRU_MIN_COS_LAT;
    }
    double lon_new = geo_wrap_rad_pi(ctx->lon_rad + v_mid[1] / ((rn_mid + alt_mid) * cos_lat_mid) * dt);

    memcpy(ctx->q_bn, q_new, sizeof(ctx->q_bn));
    memcpy(ctx->vel_ned, v_new, sizeof(ctx->vel_ned));
    ctx->lat_rad = lat_new;
    ctx->lon_rad = lon_new;
    ctx->alt_m   = alt_new;

    /* 4. Propagate 15x15 ESKF covariance */
    iru_eskf_propagate_covariance(ctx, C_mid, f_n, omega_ie_n, omega_en_n, rm, rn, g, dt);

    if (ctx->cfg.gnss_timeout_s > 0.0 && ctx->has_gnss_fix &&
        imu->timestamp_us > ctx->last_gnss_us) {
        double since_gnss = (double)(imu->timestamp_us - ctx->last_gnss_us) * 1.0e-6;
        if (since_gnss > ctx->cfg.gnss_timeout_s) {
            ctx->status = IRU_STATUS_DEAD_RECKONING;
        }
    }

    return IRU_OK;
}
