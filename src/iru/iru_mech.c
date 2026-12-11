//===-- src/iru/iru_mech.c - Wander-Azimuth Strapdown INS -------*- C23 -*-===//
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

void iru_dcm_to_quat(const double C[3][3], double q[4]) {
    double tr = C[0][0] + C[1][1] + C[2][2];
    if (tr > 0.0) {
        double s = 2.0 * sqrt(tr + 1.0);
        q[0] = 0.25 * s;
        q[1] = (C[2][1] - C[1][2]) / s;
        q[2] = (C[0][2] - C[2][0]) / s;
        q[3] = (C[1][0] - C[0][1]) / s;
    } else if (C[0][0] >= C[1][1] && C[0][0] >= C[2][2]) {
        double s = 2.0 * sqrt(1.0 + C[0][0] - C[1][1] - C[2][2]);
        q[0] = (C[2][1] - C[1][2]) / s;
        q[1] = 0.25 * s;
        q[2] = (C[0][1] + C[1][0]) / s;
        q[3] = (C[0][2] + C[2][0]) / s;
    } else if (C[1][1] >= C[2][2]) {
        double s = 2.0 * sqrt(1.0 + C[1][1] - C[0][0] - C[2][2]);
        q[0] = (C[0][2] - C[2][0]) / s;
        q[1] = (C[0][1] + C[1][0]) / s;
        q[2] = 0.25 * s;
        q[3] = (C[1][2] + C[2][1]) / s;
    } else {
        double s = 2.0 * sqrt(1.0 + C[2][2] - C[0][0] - C[1][1]);
        q[0] = (C[1][0] - C[0][1]) / s;
        q[1] = (C[0][2] + C[2][0]) / s;
        q[2] = (C[1][2] + C[2][1]) / s;
        q[3] = 0.25 * s;
    }
    geo_quat_normalize(q);
}

void iru_build_q_we(double lat_rad, double lon_rad, double wander_rad, double q_we[4]) {
    double sl = sin(lat_rad),  cl = cos(lat_rad);
    double sn = sin(lon_rad),  cn = cos(lon_rad);
    double sa = sin(wander_rad), ca = cos(wander_rad);

    /* C_we = C_ne(lat, lon) * R_z(wander_rad), columns are wander X/Y/Down in ECEF */
    double C_we[3][3] = {
        { -sl * cn * ca - sn * sa,  sl * cn * sa - sn * ca, -cl * cn },
        { -sl * sn * ca + cn * sa,  sl * sn * sa + cn * ca, -cl * sn },
        {  cl * ca,                -cl * sa,                -sl      }
    };
    iru_dcm_to_quat(C_we, q_we);
}

void iru_sync_derived_state(IRU_Context *ctx) {
    double C_we[3][3];
    geo_quat_to_dcm(ctx->q_we, C_we);

    double cos_lat = hypot(C_we[0][2], C_we[1][2]);
    ctx->lat_rad = atan2(-C_we[2][2], cos_lat);

    if (cos_lat > IRU_MIN_COS_LAT) {
        ctx->lon_rad    = atan2(-C_we[1][2], -C_we[0][2]);
        ctx->wander_rad = atan2(-C_we[2][1],  C_we[2][0]);
    } else {
        /* Exact pole: keep lon continuous and solve wander consistently from top-left block */
        ctx->lon_rad = geo_wrap_rad_pi(ctx->lon_rad);
        if (ctx->lat_rad >= 0.0) {
            double alpha_minus_lon = atan2(C_we[1][0], -C_we[0][0]);
            ctx->wander_rad = geo_wrap_rad_pi(alpha_minus_lon + ctx->lon_rad);
        } else {
            double alpha_plus_lon = atan2(C_we[1][0], C_we[0][0]);
            ctx->wander_rad = geo_wrap_rad_pi(alpha_plus_lon - ctx->lon_rad);
        }
    }

    double ca = cos(ctx->wander_rad);
    double sa = sin(ctx->wander_rad);
    ctx->vel_ned[0] = ca * ctx->vel_w[0] - sa * ctx->vel_w[1];
    ctx->vel_ned[1] = sa * ctx->vel_w[0] + ca * ctx->vel_w[1];
    ctx->vel_ned[2] = ctx->vel_w[2];

    double q_wn[4] = {cos(0.5 * ctx->wander_rad), 0.0, 0.0, sin(0.5 * ctx->wander_rad)};
    geo_quat_mul(q_wn, ctx->q_bw, ctx->q_bn);
    geo_quat_normalize(ctx->q_bn);
}

void iru_wander_inv_radii(const double C_we[3][3], double lat_rad, double alt_m,
                          double *inv_rxx, double *inv_ryy, double *inv_rxy,
                          double *rm_out, double *rn_out) {
    double rm, rn;
    geo_wgs84_radii(lat_rad, &rm, &rn);
    if (rm_out != nullptr) *rm_out = rm;
    if (rn_out != nullptr) *rn_out = rn;

    double inv_rmh = 1.0 / (rm + alt_m);
    double inv_rnh = 1.0 / (rn + alt_m);

    double cos_lat = hypot(C_we[0][2], C_we[1][2]);
    double ca = 1.0, sa = 0.0;
    if (cos_lat > IRU_MIN_COS_LAT) {
        double c_raw =  C_we[2][0];
        double s_raw = -C_we[2][1];
        double norm  = hypot(c_raw, s_raw);
        if (norm > IRU_MIN_COS_LAT) {
            ca = c_raw / norm;
            sa = s_raw / norm;
        }
    }
    /* At exact poles rm == rn so inv_rxy == 0 and inv_rxx == inv_ryy independent of alpha */
    *inv_rxx = inv_rmh * ca * ca + inv_rnh * sa * sa;
    *inv_ryy = inv_rmh * sa * sa + inv_rnh * ca * ca;
    *inv_rxy = (inv_rnh - inv_rmh) * sa * ca;
}

void iru_wander_earth_rate(const double C_we[3][3], double omega_ie_w[3]) {
    /* omega_ie^w = (C_we)^T * [0, 0, OMEGA_E]^T */
    omega_ie_w[0] = OPENADIRU_WGS84_OMEGA_E * C_we[2][0];
    omega_ie_w[1] = OPENADIRU_WGS84_OMEGA_E * C_we[2][1];
    omega_ie_w[2] = OPENADIRU_WGS84_OMEGA_E * C_we[2][2];
}

void iru_wander_transport_rate(const double C_we[3][3], double lat_rad, double alt_m,
                               const double vel_w[3], double omega_ew_w[3]) {
    double inv_rxx, inv_ryy, inv_rxy;
    iru_wander_inv_radii(C_we, lat_rad, alt_m, &inv_rxx, &inv_ryy, &inv_rxy, nullptr, nullptr);
    /* Free-azimuth condition: omega_ew_w[2] == 0 everywhere (zero polar singularity) */
    omega_ew_w[0] =  inv_rxy * vel_w[0] + inv_ryy * vel_w[1];
    omega_ew_w[1] = -inv_rxx * vel_w[0] - inv_rxy * vel_w[1];
    omega_ew_w[2] =  0.0;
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

    /* Bias-corrected body angular & velocity increments over [t_{k-1}, t_k] */
    double dtheta[3], dv[3];
    double inv_dt = 1.0 / dt;
    if (imu->mode == IRU_IMU_MODE_DELTA) {
        for (int i = 0; i < 3; ++i) {
            dtheta[i] = imu->gyro[i]  - ctx->gyro_bias[i]  * dt;
            dv[i]     = imu->accel[i] - ctx->accel_bias[i] * dt;
        }
    } else {
        for (int i = 0; i < 3; ++i) {
            dtheta[i] = (imu->gyro[i]  - ctx->gyro_bias[i])  * dt;
            dv[i]     = (imu->accel[i] - ctx->accel_bias[i]) * dt;
        }
    }
    for (int i = 0; i < 3; ++i) {
        ctx->last_omega_ib_b[i] = dtheta[i] * inv_dt;
    }

    /* Savage two-sample coning & sculling increments (when step size is steady) */
    bool use_prev = ctx->has_prev_delta && (fabs(dt - ctx->prev_dt_s) <= 0.25 * dt);

    double dphi_con[3] = {0.0, 0.0, 0.0};
    double dv_scul[3]  = {0.0, 0.0, 0.0};
    if (use_prev) {
        double c_con[3], c_s1[3], c_s2[3];
        vec3_cross(ctx->prev_dtheta, dtheta, c_con);
        vec3_cross(ctx->prev_dtheta, dv, c_s1);
        vec3_cross(ctx->prev_dv, dtheta, c_s2);
        constexpr double one_twelfth = 1.0 / 12.0;
        for (int i = 0; i < 3; ++i) {
            dphi_con[i] = one_twelfth * c_con[i];
            dv_scul[i]  = one_twelfth * (c_s1[i] + c_s2[i]);
        }
    }

    double dv_rot[3];
    vec3_cross(dtheta, dv, dv_rot);

    double phi_b[3], dv_sf_b[3];
    for (int i = 0; i < 3; ++i) {
        phi_b[i]   = dtheta[i] + dphi_con[i];
        dv_sf_b[i] = dv[i] + 0.5 * dv_rot[i] + dv_scul[i];
    }

    /* Step-start Earth & transport rates in wander frame */
    double C_we0[3][3], C_bw0[3][3];
    geo_quat_to_dcm(ctx->q_we, C_we0);
    geo_quat_to_dcm(ctx->q_bw, C_bw0);

    double lat0 = atan2(-C_we0[2][2], hypot(C_we0[0][2], C_we0[1][2]));
    double g0   = geo_wgs84_gravity(lat0, ctx->alt_m);
    double omega_ie0[3], omega_ew0[3];
    iru_wander_earth_rate(C_we0, omega_ie0);
    iru_wander_transport_rate(C_we0, lat0, ctx->alt_m, ctx->vel_w, omega_ew0);

    double zeta0[3] = {
        (omega_ie0[0] + omega_ew0[0]) * dt,
        (omega_ie0[1] + omega_ew0[1]) * dt,
        (omega_ie0[2] + omega_ew0[2]) * dt
    };

    /* 1. Strictly orthogonal velocity increment projection (body rotation already in dv_rot) */
    double neg_half_zeta0[3] = {-0.5 * zeta0[0], -0.5 * zeta0[1], -0.5 * zeta0[2]};
    double q_w_half0[4], C_w_half0[3][3];
    geo_quat_from_rotvec(neg_half_zeta0, q_w_half0);
    geo_quat_to_dcm(q_w_half0, C_w_half0);

    double dv_sf_w0[3], dv_sf_w[3];
    mat3_mul_vec(C_bw0, dv_sf_b, dv_sf_w0);
    mat3_mul_vec(C_w_half0, dv_sf_w0, dv_sf_w);

    /* 2. Predictor-corrector velocity update in wander frame */
    double v_old[3] = {ctx->vel_w[0], ctx->vel_w[1], ctx->vel_w[2]};
    double cor_w0[3] = {
        2.0 * omega_ie0[0] + omega_ew0[0],
        2.0 * omega_ie0[1] + omega_ew0[1],
        2.0 * omega_ie0[2] + omega_ew0[2]
    };
    double cor_acc0[3];
    vec3_cross(cor_w0, v_old, cor_acc0);

    double v_pred[3] = {
        v_old[0] + dv_sf_w[0] - cor_acc0[0] * dt,
        v_old[1] + dv_sf_w[1] - cor_acc0[1] * dt,
        v_old[2] + dv_sf_w[2] + (g0 - cor_acc0[2]) * dt
    };
    double v_mid[3] = {
        0.5 * (v_old[0] + v_pred[0]),
        0.5 * (v_old[1] + v_pred[1]),
        0.5 * (v_old[2] + v_pred[2])
    };
    double alt_mid = ctx->alt_m - 0.5 * v_mid[2] * dt;

    /* Midpoint Earth-to-wander orientation */
    double half_ew0[3] = {0.5 * omega_ew0[0] * dt, 0.5 * omega_ew0[1] * dt, 0.0};
    double dq_we_half[4], q_we_mid[4], C_we_mid[3][3];
    geo_quat_from_rotvec(half_ew0, dq_we_half);
    geo_quat_mul(ctx->q_we, dq_we_half, q_we_mid);
    geo_quat_normalize(q_we_mid);
    geo_quat_to_dcm(q_we_mid, C_we_mid);

    double lat_mid = atan2(-C_we_mid[2][2], hypot(C_we_mid[0][2], C_we_mid[1][2]));
    double g_mid   = geo_wgs84_gravity(lat_mid, alt_mid);
    double omega_ie_mid[3], omega_ew_mid[3];
    iru_wander_earth_rate(C_we_mid, omega_ie_mid);
    iru_wander_transport_rate(C_we_mid, lat_mid, alt_mid, v_mid, omega_ew_mid);

    double cor_w_mid[3] = {
        2.0 * omega_ie_mid[0] + omega_ew_mid[0],
        2.0 * omega_ie_mid[1] + omega_ew_mid[1],
        2.0 * omega_ie_mid[2] + omega_ew_mid[2]
    };
    double cor_acc_mid[3];
    vec3_cross(cor_w_mid, v_mid, cor_acc_mid);

    double v_new[3] = {
        v_old[0] + dv_sf_w[0] - cor_acc_mid[0] * dt,
        v_old[1] + dv_sf_w[1] - cor_acc_mid[1] * dt,
        v_old[2] + dv_sf_w[2] + (g_mid - cor_acc_mid[2]) * dt
    };

    /* 3. Singularity-free Wander-Azimuth position update (q_we & altitude) */
    double v_mid_final[3] = {
        0.5 * (v_old[0] + v_new[0]),
        0.5 * (v_old[1] + v_new[1]),
        0.5 * (v_old[2] + v_new[2])
    };
    double alt_new = ctx->alt_m - v_mid_final[2] * dt;
    double alt_mid_final = 0.5 * (ctx->alt_m + alt_new);

    double inv_rxx_mid, inv_ryy_mid, inv_rxy_mid, rm_mid, rn_mid;
    iru_wander_inv_radii(C_we_mid, lat_mid, alt_mid_final,
                         &inv_rxx_mid, &inv_ryy_mid, &inv_rxy_mid, &rm_mid, &rn_mid);
    double omega_ew_final[3] = {
         inv_rxy_mid * v_mid_final[0] + inv_ryy_mid * v_mid_final[1],
        -inv_rxx_mid * v_mid_final[0] - inv_rxy_mid * v_mid_final[1],
         0.0
    };

    double dtheta_we[3] = {omega_ew_final[0] * dt, omega_ew_final[1] * dt, 0.0};
    double dq_we[4], q_we_new[4];
    geo_quat_from_rotvec(dtheta_we, dq_we);
    geo_quat_mul(ctx->q_we, dq_we, q_we_new);
    geo_quat_normalize(q_we_new);

    /* 4. Strictly orthogonal attitude update: q_bw(k) = Exp(-zeta_w) * q_bw(k-1) * Exp(phi_b) */
    double neg_zeta_mid[3] = {
        -(omega_ie_mid[0] + omega_ew_final[0]) * dt,
        -(omega_ie_mid[1] + omega_ew_final[1]) * dt,
        -(omega_ie_mid[2] + omega_ew_final[2]) * dt
    };
    double q_w_step[4], q_b_step[4], q_tmp[4], q_bw_new[4];
    geo_quat_from_rotvec(neg_zeta_mid, q_w_step);
    geo_quat_from_rotvec(phi_b, q_b_step);
    geo_quat_mul(q_w_step, ctx->q_bw, q_tmp);
    geo_quat_mul(q_tmp, q_b_step, q_bw_new);
    geo_quat_normalize(q_bw_new);

    /* Strictly orthogonal midpoint DCM for ESKF covariance propagation */
    double neg_half_zeta_mid[3] = {0.5 * neg_zeta_mid[0], 0.5 * neg_zeta_mid[1], 0.5 * neg_zeta_mid[2]};
    double half_phi_b[3]        = {0.5 * phi_b[0], 0.5 * phi_b[1], 0.5 * phi_b[2]};
    double q_w_hm[4], q_b_hm[4], q_bw_mid[4], C_bw_mid[3][3];
    geo_quat_from_rotvec(neg_half_zeta_mid, q_w_hm);
    geo_quat_from_rotvec(half_phi_b, q_b_hm);
    geo_quat_mul(q_w_hm, ctx->q_bw, q_tmp);
    geo_quat_mul(q_tmp, q_b_hm, q_bw_mid);
    geo_quat_normalize(q_bw_mid);
    geo_quat_to_dcm(q_bw_mid, C_bw_mid);

    /* Commit authoritative Wander-Azimuth state & sync geodetic/NED projections */
    memcpy(ctx->q_we, q_we_new, sizeof(ctx->q_we));
    memcpy(ctx->vel_w, v_new, sizeof(ctx->vel_w));
    memcpy(ctx->q_bw, q_bw_new, sizeof(ctx->q_bw));
    ctx->alt_m = alt_new;

    memcpy(ctx->prev_dtheta, dtheta, sizeof(ctx->prev_dtheta));
    memcpy(ctx->prev_dv, dv, sizeof(ctx->prev_dv));
    ctx->prev_dt_s      = dt;
    ctx->has_prev_delta = true;

    iru_sync_derived_state(ctx);

    /* 5. Propagate singularity-free 15x15 Wander-Azimuth ESKF covariance */
    double f_w_avg[3] = {dv_sf_w[0] * inv_dt, dv_sf_w[1] * inv_dt, dv_sf_w[2] * inv_dt};
    iru_eskf_propagate_covariance(ctx, C_bw_mid, f_w_avg, omega_ie_mid, omega_ew_final,
                                  inv_rxx_mid, inv_ryy_mid, inv_rxy_mid, rm_mid, rn_mid, g_mid, dt);

    if (ctx->status != IRU_STATUS_ALIGNING &&
        ctx->cfg.gnss_timeout_s > 0.0 && ctx->has_gnss_fix &&
        imu->timestamp_us > ctx->last_gnss_us) {
        double since_gnss = (double)(imu->timestamp_us - ctx->last_gnss_us) * 1.0e-6;
        if (since_gnss > ctx->cfg.gnss_timeout_s) {
            ctx->status = IRU_STATUS_DEAD_RECKONING;
        }
    }

    return IRU_OK;
}
