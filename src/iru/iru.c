//===-- src/iru/iru.c - IRU lifecycle, aiding & output API ------*- C23 -*-===//

#include "iru_internal.h"
#include <math.h>
#include <string.h>

static double iru_max_d(double a, double b) {
    return (a > b) ? a : b;
}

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

static double wmm_declination(const WMM_Model *model,
                              double longitude_deg,
                              double latitude_deg,
                              double alt_m,
                              double decimal_year,
                              enum BLACKOUT_ZONE *boz_out) {
    WMM_Result res = {};
    if (wmm_compute(model, latitude_deg, longitude_deg, alt_m, decimal_year, &res) != WMM_OK) {
        if (boz_out != nullptr) *boz_out = UNRELIABLE;
        return 0.0;
    }
    if (boz_out != nullptr) *boz_out = res.boz;
    return res.declination_deg;
}

enum BLACKOUT_ZONE iru_get_boz(double longitude_deg, double latitude_deg) {
    enum BLACKOUT_ZONE boz = NORMAL;
    (void)wmm_declination(nullptr, longitude_deg, latitude_deg, 0.0, 2025.0, &boz);
    return boz;
}

double iru_get_magnetic_offset_ex(double longitude_deg, double latitude_deg,
                                  double alt_m, double decimal_year) {
    return wmm_declination(nullptr, longitude_deg, latitude_deg, alt_m, decimal_year, nullptr);
}

double iru_get_magnetic_offset(double longitude_deg, double latitude_deg) {
    return wmm_declination(nullptr, longitude_deg, latitude_deg, 0.0, 2025.0, nullptr);
}

double iru_get_true_heading(double longitude_deg, double latitude_deg, double magnetic_heading_deg) {
    double variation = iru_get_magnetic_offset(longitude_deg, latitude_deg);
    return geo_wrap_deg_360(magnetic_heading_deg + variation);
}

double iru_get_magnetic_heading(double longitude_deg, double latitude_deg, double true_heading_deg) {
    double variation = iru_get_magnetic_offset(longitude_deg, latitude_deg);
    return geo_wrap_deg_360(true_heading_deg - variation);
}

void iru_config_default_rlg(IRU_Config *cfg) {
    if (cfg == nullptr) return;
    *cfg = (IRU_Config){
        .gyro_noise_rad_s_sqrthz    = 1.5e-6,
        .accel_noise_m_s2_sqrthz    = 5.0e-4,
        .gyro_bias_rw_rad_s2_sqrthz = 1.0e-8,
        .accel_bias_rw_m_s3_sqrthz  = 5.0e-6,
        .gyro_bias_tau_s            = 3'600.0,
        .accel_bias_tau_s           = 3'600.0,
        .default_gnss_h_acc_m       = 2.5,
        .default_gnss_v_acc_m       = 4.0,
        .default_gnss_vel_acc_mps   = 0.15,
        .default_mag_heading_acc_deg = 3.0,
        .init_pos_h_sigma_m         = 5.0,
        .init_pos_v_sigma_m         = 8.0,
        .init_vel_sigma_mps         = 0.5,
        .init_tilt_sigma_deg        = 0.2,
        .init_heading_sigma_deg     = 1.0,
        .init_accel_bias_sigma_m_s2 = 5.0e-3,
        .init_gyro_bias_sigma_rad_s = 5.0e-6,
        .gnss_timeout_s             = 5.0,
        .innovation_gate_sigma      = 0.0,
        .gnss_lever_arm_b           = {0.0, 0.0, 0.0},
        .gnss_reacq_reject_count    = 6u,
        .gnss_reacq_reset_biases    = false,
        .decimal_year               = 2025.0,
        .wmm_model                  = nullptr
    };
}

void iru_config_default_mems(IRU_Config *cfg) {
    if (cfg == nullptr) return;
    *cfg = (IRU_Config){
        .gyro_noise_rad_s_sqrthz    = 1.5e-3,
        .accel_noise_m_s2_sqrthz    = 1.5e-2,
        .gyro_bias_rw_rad_s2_sqrthz = 1.0e-5,
        .accel_bias_rw_m_s3_sqrthz  = 5.0e-4,
        .gyro_bias_tau_s            = 600.0,
        .accel_bias_tau_s           = 600.0,
        .default_gnss_h_acc_m       = 3.0,
        .default_gnss_v_acc_m       = 5.0,
        .default_gnss_vel_acc_mps   = 0.25,
        .default_mag_heading_acc_deg = 3.0,
        .init_pos_h_sigma_m         = 10.0,
        .init_pos_v_sigma_m         = 15.0,
        .init_vel_sigma_mps         = 1.0,
        .init_tilt_sigma_deg        = 2.0,
        .init_heading_sigma_deg     = 5.0,
        .init_accel_bias_sigma_m_s2 = 0.1,
        .init_gyro_bias_sigma_rad_s = 2.0e-3,
        .gnss_timeout_s             = 5.0,
        .innovation_gate_sigma      = 0.0,
        .gnss_lever_arm_b           = {0.0, 0.0, 0.0},
        .gnss_reacq_reject_count    = 6u,
        .gnss_reacq_reset_biases    = false,
        .decimal_year               = 2025.0,
        .wmm_model                  = nullptr
    };
}

int iru_init(IRU_Context *ctx, const IRU_Config *cfg, const IRU_InitState *init) {
    if (ctx == nullptr || init == nullptr) return IRU_ERR_NULL_ARG;
    if (!isfinite(init->lat_deg) || !isfinite(init->lon_deg) || !isfinite(init->alt_m)) {
        return IRU_ERR_INVALID_DATA;
    }

    *ctx = (IRU_Context){};
    if (cfg != nullptr) {
        ctx->cfg = *cfg;
    } else {
        iru_config_default_rlg(&ctx->cfg);
    }
    if (ctx->cfg.decimal_year <= 0.0) {
        ctx->cfg.decimal_year = 2025.0;
    }

    double true_heading_deg = geo_wrap_deg_360(init->heading_deg);
    if (init->heading_is_magnetic) {
        double var = wmm_declination(ctx->cfg.wmm_model, init->lon_deg, init->lat_deg,
                                     init->alt_m, ctx->cfg.decimal_year, nullptr);
        true_heading_deg = geo_wrap_deg_360(init->heading_deg + var);
    }

    double lat_rad = iru_clamp(init->lat_deg, -90.0, 90.0) * IRU_DEG_TO_RAD;
    double lon_rad = geo_wrap_rad_pi(init->lon_deg * IRU_DEG_TO_RAD);

    ctx->lat_rad    = lat_rad;
    ctx->lon_rad    = lon_rad;
    ctx->wander_rad = 0.0;
    ctx->alt_m      = init->alt_m;

    /* Initialize Wander-Azimuth frame aligned with local NED (alpha = 0) */
    iru_build_q_we(lat_rad, lon_rad, 0.0, ctx->q_we);
    memcpy(ctx->vel_w, init->vel_ned, sizeof(ctx->vel_w));
    geo_euler_to_quat(init->roll_deg * IRU_DEG_TO_RAD,
                      init->pitch_deg * IRU_DEG_TO_RAD,
                      true_heading_deg * IRU_DEG_TO_RAD,
                      ctx->q_bw);
    iru_sync_derived_state(ctx);

    ctx->last_imu_us  = init->timestamp_us;
    ctx->last_gnss_us = init->timestamp_us;
    ctx->has_imu_time = (init->timestamp_us > 0);
    ctx->has_gnss_fix = false;
    ctx->status       = IRU_STATUS_NAV;

    double ph = ctx->cfg.init_pos_h_sigma_m;
    double pv = ctx->cfg.init_pos_v_sigma_m;
    double v0 = ctx->cfg.init_vel_sigma_mps;
    double t0 = ctx->cfg.init_tilt_sigma_deg * IRU_DEG_TO_RAD;
    double h0 = ctx->cfg.init_heading_sigma_deg * IRU_DEG_TO_RAD;
    double ba = ctx->cfg.init_accel_bias_sigma_m_s2;
    double bg = ctx->cfg.init_gyro_bias_sigma_rad_s;

    ctx->P[0][0] = ph * ph;
    ctx->P[1][1] = ph * ph;
    ctx->P[2][2] = pv * pv;
    ctx->P[3][3] = v0 * v0;
    ctx->P[4][4] = v0 * v0;
    ctx->P[5][5] = v0 * v0;
    ctx->P[6][6] = t0 * t0;
    ctx->P[7][7] = t0 * t0;
    ctx->P[8][8] = h0 * h0;
    ctx->P[9][9] = ctx->P[10][10] = ctx->P[11][11] = ba * ba;
    ctx->P[12][12] = ctx->P[13][13] = ctx->P[14][14] = bg * bg;

    return IRU_OK;
}

static void iru_inflate_for_reacquisition(IRU_Context *ctx,
                                          double obs_pos_h_err,
                                          double obs_vel_h_err) {
    /*
     * Tier-1 covariance reacquisition:
     * Preserve converged IMU biases by default (only clamp physically absurd bias
     * runaway or zero them if cfg.gnss_reacq_reset_biases == true). Widen P cleanly
     * into a guaranteed SPD diagonal envelope scaled to cover the consistent GNSS
     * offset so subsequent fixes re-lock without throwing away healthy bias calibration.
     */
    double diag_old[IRU_ESKF_DIM];
    for (int i = 0; i < IRU_ESKF_DIM; ++i) {
        diag_old[i] = ctx->P[i][i];
    }
    memset(ctx->P, 0, sizeof(ctx->P));

    if (ctx->cfg.gnss_reacq_reset_biases) {
        memset(ctx->accel_bias, 0, sizeof(ctx->accel_bias));
        memset(ctx->gyro_bias, 0, sizeof(ctx->gyro_bias));
    } else {
        double max_ba = iru_max_d(ctx->cfg.init_accel_bias_sigma_m_s2 * 10.0, 2.0);
        double max_bg = iru_max_d(ctx->cfg.init_gyro_bias_sigma_rad_s * 20.0, 0.05);
        for (int i = 0; i < 3; ++i) {
            ctx->accel_bias[i] = iru_clamp(ctx->accel_bias[i], -max_ba, max_ba);
            ctx->gyro_bias[i]  = iru_clamp(ctx->gyro_bias[i],  -max_bg, max_bg);
        }
    }

    double ph = iru_max_d(iru_max_d(ctx->cfg.init_pos_h_sigma_m, 200.0), obs_pos_h_err);
    double pv = iru_max_d(ctx->cfg.init_pos_v_sigma_m, 80.0);
    double v0 = iru_max_d(iru_max_d(ctx->cfg.init_vel_sigma_mps, 25.0), obs_vel_h_err);
    double t0 = iru_max_d(ctx->cfg.init_tilt_sigma_deg, 10.0) * IRU_DEG_TO_RAD;
    double h0 = iru_max_d(ctx->cfg.init_heading_sigma_deg, 8.0) * IRU_DEG_TO_RAD;
    double ba = iru_max_d(ctx->cfg.init_accel_bias_sigma_m_s2 * 1.5, 0.015);
    double bg = iru_max_d(ctx->cfg.init_gyro_bias_sigma_rad_s * 10.0, 0.0005);

    ctx->P[0][0] = iru_max_d(diag_old[0], ph * ph);
    ctx->P[1][1] = iru_max_d(diag_old[1], ph * ph);
    ctx->P[2][2] = iru_max_d(diag_old[2], pv * pv);
    ctx->P[3][3] = iru_max_d(diag_old[3], v0 * v0);
    ctx->P[4][4] = iru_max_d(diag_old[4], v0 * v0);
    ctx->P[5][5] = iru_max_d(diag_old[5], v0 * v0);
    ctx->P[6][6] = iru_max_d(diag_old[6], t0 * t0);
    ctx->P[7][7] = iru_max_d(diag_old[7], t0 * t0);
    ctx->P[8][8] = iru_max_d(diag_old[8], h0 * h0);
    for (int i = 0; i < 3; ++i) {
        ctx->P[9 + i][9 + i]   = iru_max_d(diag_old[9 + i],  ba * ba);
        ctx->P[12 + i][12 + i] = iru_max_d(diag_old[12 + i], bg * bg);
    }
}

/* Compute exact local wander-frame horizontal displacement from INS to reference lat/lon (pole-safe) */
void iru_horiz_residual_w(const double C_we[3][3], double ins_lat_rad, double ins_alt_m,
                          double ref_lat_rad, double ref_lon_rad,
                          double *rx_w, double *ry_w) {
    double cl_g = cos(ref_lat_rad), sl_g = sin(ref_lat_rad);
    double cn_g = cos(ref_lon_rad), sn_g = sin(ref_lon_rad);
    double u_d_gnss_e[3] = {-cl_g * cn_g, -cl_g * sn_g, -sl_g};

    double d_w[3];
    mat3_T_mul_vec(C_we, u_d_gnss_e, d_w);

    double sin_ang = hypot(d_w[0], d_w[1]);
    double ang_scale = 1.0;
    if (sin_ang > 1.0e-12) {
        double ang = atan2(sin_ang, d_w[2]);
        ang_scale = ang / sin_ang;
    }
    double delta_x = -d_w[0] * ang_scale;
    double delta_y = -d_w[1] * ang_scale;

    double rm, rn;
    geo_wgs84_radii(ins_lat_rad, &rm, &rn);
    double rm_h = rm + ins_alt_m;
    double rn_h = rn + ins_alt_m;

    double cos_lat = hypot(C_we[0][2], C_we[1][2]);
    double ca = 1.0, sa = 0.0;
    if (cos_lat > IRU_MIN_COS_LAT) {
        double norm = hypot(C_we[2][0], -C_we[2][1]);
        if (norm > IRU_MIN_COS_LAT) {
            ca =  C_we[2][0] / norm;
            sa = -C_we[2][1] / norm;
        }
    }

    double r_xx = rm_h * ca * ca + rn_h * sa * sa;
    double r_yy = rm_h * sa * sa + rn_h * ca * ca;
    double r_xy = (rn_h - rm_h) * sa * ca;

    *rx_w = r_xx * delta_x + r_xy * delta_y;
    *ry_w = r_xy * delta_x + r_yy * delta_y;
}

/* Verify kinematic self-consistency across consecutive rejected GNSS fixes */
static bool gnss_reject_is_kinematically_consistent(const IRU_Context *ctx,
                                                    uint64_t ts_us,
                                                    double lat_rad, double lon_rad, double alt_m,
                                                    const double vel_ned[3],
                                                    double h_sigma, double vel_sigma) {
    if (!ctx->has_rejected_gnss) return false;
    if (h_sigma > 30.0) return false; /* Reject degraded jamming/multipath fixes for reacq */
    if (ts_us <= ctx->last_rejected_gnss_us) return false;

    double dt_g = (double)(ts_us - ctx->last_rejected_gnss_us) * 1.0e-6;
    if (dt_g < 0.05 || dt_g > 10.0) return false;

    double q_prev[4], C_prev[3][3];
    iru_build_q_we(ctx->last_rejected_lat_rad, ctx->last_rejected_lon_rad, 0.0, q_prev);
    geo_quat_to_dcm(q_prev, C_prev);

    double dp_n = 0.0, dp_e = 0.0;
    iru_horiz_residual_w(C_prev, ctx->last_rejected_lat_rad, ctx->last_rejected_alt_m,
                         lat_rad, lon_rad, &dp_n, &dp_e);

    double vn_avg = 0.5 * (ctx->last_rejected_vel_ned[0] + vel_ned[0]);
    double ve_avg = 0.5 * (ctx->last_rejected_vel_ned[1] + vel_ned[1]);
    double pos_err = hypot(dp_n - vn_avg * dt_g, dp_e - ve_avg * dt_g);

    double dv_h = hypot(vel_ned[0] - ctx->last_rejected_vel_ned[0],
                        vel_ned[1] - ctx->last_rejected_vel_ned[1]);
    double accel_h = dv_h / dt_g;
    double alt_rate = fabs(alt_m - ctx->last_rejected_alt_m) / dt_g;

    double max_pos_err = iru_max_d(20.0, 3.0 * h_sigma + 3.0 * vel_sigma * dt_g);
    return (pos_err <= max_pos_err) && (accel_h <= 50.0) && (alt_rate <= 200.0);
}

int iru_feed_gnss(IRU_Context *ctx, const IRU_GnssSample *gnss) {
    if (ctx == nullptr || gnss == nullptr) return IRU_ERR_NULL_ARG;
    if (ctx->status == IRU_STATUS_UNINITIALIZED) return IRU_ERR_NOT_INITIALIZED;
    if (gnss->valid_flags == 0) return IRU_ERR_INVALID_DATA;

    double C_we[3][3], C_bw[3][3];
    geo_quat_to_dcm(ctx->q_we, C_we);
    geo_quat_to_dcm(ctx->q_bw, C_bw);

    double ca = cos(ctx->wander_rad);
    double sa = sin(ctx->wander_rad);

    /* IMU-to-GNSS lever-arm terms in wander frame (zero overhead when lever arm == 0) */
    const double *lb = ctx->cfg.gnss_lever_arm_b;
    bool has_lever = (lb[0] != 0.0 || lb[1] != 0.0 || lb[2] != 0.0);
    double lever_w[3] = {0.0, 0.0, 0.0};
    double v_lever_w[3] = {0.0, 0.0, 0.0};
    if (has_lever) {
        mat3_mul_vec(C_bw, lb, lever_w);

        double omega_ie_w[3], omega_ie_b[3], omega_eb_b[3], w_x_l[3];
        iru_wander_earth_rate(C_we, omega_ie_w);
        mat3_T_mul_vec(C_bw, omega_ie_w, omega_ie_b);
        for (int i = 0; i < 3; ++i) {
            omega_eb_b[i] = ctx->last_omega_ib_b[i] - omega_ie_b[i];
        }
        vec3_cross(omega_eb_b, lb, w_x_l);
        mat3_mul_vec(C_bw, w_x_l, v_lever_w);
    }

    double dx[IRU_ESKF_DIM] = {};
    bool any_applied = false;
    bool has_pos = (gnss->valid_flags & IRU_GNSS_HAS_POS) != 0;
    bool has_vel = (gnss->valid_flags & (IRU_GNSS_HAS_VEL | IRU_GNSS_HAS_TRACK)) != 0;

    double gnss_lat_rad = gnss->lat_deg * IRU_DEG_TO_RAD;
    double gnss_lon_rad = geo_wrap_rad_pi(gnss->lon_deg * IRU_DEG_TO_RAD);
    double gnss_alt_m   = (gnss->valid_flags & IRU_GNSS_HAS_ALT) ? gnss->alt_m : ctx->alt_m;

    double gnss_vel_ned[3] = {0.0, 0.0, 0.0};
    if (gnss->valid_flags & IRU_GNSS_HAS_VEL) {
        memcpy(gnss_vel_ned, gnss->vel_ned, sizeof(gnss_vel_ned));
    } else if (gnss->valid_flags & IRU_GNSS_HAS_TRACK) {
        double trk_rad = gnss->track_true_deg * IRU_DEG_TO_RAD;
        gnss_vel_ned[0] = gnss->ground_speed_mps * cos(trk_rad);
        gnss_vel_ned[1] = gnss->ground_speed_mps * sin(trk_rad);
        gnss_vel_ned[2] = ctx->vel_ned[2];
    }

    for (int attempt = 0; attempt < 2; ++attempt) {
        memset(dx, 0, sizeof(dx));
        any_applied = false;
        bool pos_rejected = false;
        bool vel_rejected = false;

        double h_sigma   = (gnss->h_acc_m > 0.0) ? gnss->h_acc_m : ctx->cfg.default_gnss_h_acc_m;
        double vel_sigma = (gnss->vel_acc_mps > 0.0) ? gnss->vel_acc_mps : ctx->cfg.default_gnss_vel_acc_mps;
        double obs_pos_h_err = 0.0;
        double obs_vel_h_err = 0.0;

        if (has_pos) {
            double rx_w = 0.0, ry_w = 0.0;
            iru_horiz_residual_w(C_we, ctx->lat_rad, ctx->alt_m,
                                 gnss_lat_rad, gnss_lon_rad, &rx_w, &ry_w);
            rx_w -= lever_w[0];
            ry_w -= lever_w[1];
            obs_pos_h_err = hypot(rx_w, ry_w);

            /* H_p_row[k] = e_k^T + (- [lever_w]_x )[k, :] * dpsi_w */
            double hx[IRU_ESKF_DIM] = {};
            double hy[IRU_ESKF_DIM] = {};
            hx[0] = 1.0;
            hy[1] = 1.0;
            if (has_lever) {
                hx[7] =  lever_w[2];
                hx[8] = -lever_w[1];
                hy[6] = -lever_w[2];
                hy[8] =  lever_w[0];
            }

            bool pos_gated = false;
            if (ctx->cfg.innovation_gate_sigma > 0.0 && h_sigma > 0.0) {
                double R_h = h_sigma * h_sigma;
                double sx = R_h, sy = R_h;
                if (has_lever) {
                    for (int i = 0; i < IRU_ESKF_DIM; ++i) {
                        for (int j = 0; j < IRU_ESKF_DIM; ++j) {
                            sx += hx[i] * ctx->P[i][j] * hx[j];
                            sy += hy[i] * ctx->P[i][j] * hy[j];
                        }
                    }
                } else {
                    sx += ctx->P[0][0];
                    sy += ctx->P[1][1];
                }
                double gate = ctx->cfg.innovation_gate_sigma;
                if (fabs(rx_w) > gate * sqrt(sx) || fabs(ry_w) > gate * sqrt(sy)) {
                    pos_gated = true;
                }
            }
            if (!pos_gated) {
                int rc0 = has_lever ? iru_eskf_row_update(ctx, hx, rx_w, h_sigma, dx)
                                    : iru_eskf_scalar_update(ctx, 0, rx_w, h_sigma, dx);
                if (rc0 == IRU_OK) any_applied = true; else pos_rejected = true;

                int rc1 = has_lever ? iru_eskf_row_update(ctx, hy, ry_w, h_sigma, dx)
                                    : iru_eskf_scalar_update(ctx, 1, ry_w, h_sigma, dx);
                if (rc1 == IRU_OK) any_applied = true; else pos_rejected = true;
            } else {
                pos_rejected = true;
            }
        }

        if (gnss->valid_flags & IRU_GNSS_HAS_ALT) {
            double v_sigma = (gnss->v_acc_m > 0.0) ? gnss->v_acc_m : ctx->cfg.default_gnss_v_acc_m;
            double rz_w = -(gnss->alt_m - ctx->alt_m) - lever_w[2];
            int rc;
            if (has_lever) {
                double hz[IRU_ESKF_DIM] = {};
                hz[2] = 1.0;
                hz[6] =  lever_w[1];
                hz[7] = -lever_w[0];
                rc = iru_eskf_row_update(ctx, hz, rz_w, v_sigma, dx);
            } else {
                rc = iru_eskf_scalar_update(ctx, 2, rz_w, v_sigma, dx);
            }
            if (rc == IRU_OK) any_applied = true;
        }

        if (has_vel) {
            /* Rotate measured NED velocity into wander frame: v_w = R_z(-alpha) * v_ned */
            double v_meas_w[3] = {
                 ca * gnss_vel_ned[0] + sa * gnss_vel_ned[1],
                -sa * gnss_vel_ned[0] + ca * gnss_vel_ned[1],
                 gnss_vel_ned[2]
            };
            double rv_w[3] = {
                v_meas_w[0] - (ctx->vel_w[0] + v_lever_w[0]),
                v_meas_w[1] - (ctx->vel_w[1] + v_lever_w[1]),
                v_meas_w[2] - (ctx->vel_w[2] + v_lever_w[2])
            };
            obs_vel_h_err = hypot(rv_w[0], rv_w[1]);

            /* Gate horizontal velocity atomically so a rejected 3D vel packet does not leak vz */
            bool vel_h_gated = false;
            if (ctx->cfg.innovation_gate_sigma > 0.0 && vel_sigma > 0.0) {
                double R_v = vel_sigma * vel_sigma;
                double svx = ctx->P[3][3] + R_v;
                double svy = ctx->P[4][4] + R_v;
                double gate = ctx->cfg.innovation_gate_sigma;
                if (fabs(rv_w[0] - dx[3]) > gate * sqrt(svx) ||
                    fabs(rv_w[1] - dx[4]) > gate * sqrt(svy)) {
                    vel_h_gated = true;
                }
            }

            if (vel_h_gated) {
                vel_rejected = true;
            } else {
                int axes = (gnss->valid_flags & IRU_GNSS_HAS_VEL) ? 3 : 2;
                for (int i = 0; i < axes; ++i) {
                    int rc;
                    if (has_lever) {
                        double hv[IRU_ESKF_DIM] = {};
                        hv[3 + i] = 1.0;
                        if (i == 0) { hv[7] =  v_lever_w[2]; hv[8] = -v_lever_w[1]; }
                        if (i == 1) { hv[6] = -v_lever_w[2]; hv[8] =  v_lever_w[0]; }
                        if (i == 2) { hv[6] =  v_lever_w[1]; hv[7] = -v_lever_w[0]; }
                        rc = iru_eskf_row_update(ctx, hv, rv_w[i], vel_sigma, dx);
                    } else {
                        rc = iru_eskf_scalar_update(ctx, 3 + i, rv_w[i], vel_sigma, dx);
                    }
                    if (rc == IRU_OK) any_applied = true;
                    else if (rc == IRU_ERR_OUTLIER_REJECTED && i < 2) vel_rejected = true;
                }
            }
        }

        /*
         * Safe INS divergence lockout recovery:
         * Require BOTH horizontal pos & vel rejection AND kinematic self-consistency
         * across consecutive rejected GNSS samples before triggering Tier-1 reacquisition.
         */
        if (has_pos && has_vel && pos_rejected && vel_rejected) {
            if (attempt == 0 && ctx->cfg.gnss_reacq_reject_count > 0u) {
                bool consistent = gnss_reject_is_kinematically_consistent(
                    ctx, gnss->timestamp_us, gnss_lat_rad, gnss_lon_rad, gnss_alt_m,
                    gnss_vel_ned, h_sigma, vel_sigma);
                if (consistent) {
                    ++ctx->gnss_reject_streak;
                } else {
                    ctx->gnss_reject_streak = (h_sigma <= 30.0) ? 1u : 0u;
                }

                ctx->has_rejected_gnss     = true;
                ctx->last_rejected_gnss_us = gnss->timestamp_us;
                ctx->last_rejected_lat_rad = gnss_lat_rad;
                ctx->last_rejected_lon_rad = gnss_lon_rad;
                ctx->last_rejected_alt_m   = gnss_alt_m;
                memcpy(ctx->last_rejected_vel_ned, gnss_vel_ned, sizeof(ctx->last_rejected_vel_ned));

                if (ctx->gnss_reject_streak >= ctx->cfg.gnss_reacq_reject_count) {
                    iru_inflate_for_reacquisition(ctx, obs_pos_h_err, obs_vel_h_err);
                    ctx->gnss_reject_streak = 0;
                    ctx->has_rejected_gnss  = false;
                    continue;
                }
            }
        } else {
            ctx->gnss_reject_streak = 0;
            ctx->has_rejected_gnss  = false;
        }

        if (!any_applied) return IRU_ERR_OUTLIER_REJECTED;
        break;
    }

    iru_eskf_inject_error(ctx, dx);
    ctx->last_gnss_us = gnss->timestamp_us;
    ctx->has_gnss_fix = true;
    ctx->status       = IRU_STATUS_NAV;
    return IRU_OK;
}

int iru_feed_mag(IRU_Context *ctx, const IRU_MagSample *mag) {
    if (ctx == nullptr || mag == nullptr) return IRU_ERR_NULL_ARG;
    if (ctx->status == IRU_STATUS_UNINITIALIZED) return IRU_ERR_NOT_INITIALIZED;

    double lon_deg = ctx->lon_rad * IRU_RAD_TO_DEG;
    double lat_deg = ctx->lat_rad * IRU_RAD_TO_DEG;
    enum BLACKOUT_ZONE boz = NORMAL;
    double var = wmm_declination(ctx->cfg.wmm_model, lon_deg, lat_deg,
                                 ctx->alt_m, ctx->cfg.decimal_year, &boz);
    if (boz == UNRELIABLE) return IRU_ERR_OUTLIER_REJECTED;

    double true_hdg_rad = geo_wrap_deg_360(mag->heading_mag_deg + var) * IRU_DEG_TO_RAD;
    double yaw_w_meas   = true_hdg_rad - ctx->wander_rad;
    double yaw_w_est    = 0.0;
    geo_quat_to_euler(ctx->q_bw, nullptr, nullptr, &yaw_w_est);

    double r_yaw = geo_wrap_rad_pi(yaw_w_meas - yaw_w_est);
    double acc_deg = (mag->heading_acc_deg > 0.0) ? mag->heading_acc_deg : ctx->cfg.default_mag_heading_acc_deg;

    double dx[IRU_ESKF_DIM] = {};
    int rc = iru_eskf_scalar_update(ctx, 8, r_yaw, acc_deg * IRU_DEG_TO_RAD, dx);
    if (rc != IRU_OK) return rc;

    iru_eskf_inject_error(ctx, dx);
    return IRU_OK;
}

int iru_feed_baro_alt(IRU_Context *ctx, [[maybe_unused]] uint64_t timestamp_us, double alt_m, double acc_m) {
    if (ctx == nullptr) return IRU_ERR_NULL_ARG;
    if (ctx->status == IRU_STATUS_UNINITIALIZED) return IRU_ERR_NOT_INITIALIZED;

    double sigma = (acc_m > 0.0) ? acc_m : ctx->cfg.default_gnss_v_acc_m;
    double dx[IRU_ESKF_DIM] = {};
    int rc = iru_eskf_scalar_update(ctx, 2, -(alt_m - ctx->alt_m), sigma, dx);
    if (rc != IRU_OK) return rc;

    iru_eskf_inject_error(ctx, dx);
    return IRU_OK;
}

int iru_get_output(const IRU_Context *ctx, IRU_Output *out) {
    if (ctx == nullptr || out == nullptr) return IRU_ERR_NULL_ARG;
    if (ctx->status == IRU_STATUS_UNINITIALIZED) return IRU_ERR_NOT_INITIALIZED;

    *out = (IRU_Output){
        .timestamp_us = ctx->last_imu_us,
        .status       = ctx->status,
        .lat_deg      = ctx->lat_rad * IRU_RAD_TO_DEG,
        .lon_deg      = ctx->lon_rad * IRU_RAD_TO_DEG,
        .alt_m        = ctx->alt_m
    };

    double roll_r, pitch_r, yaw_w_r;
    geo_quat_to_euler(ctx->q_bw, &roll_r, &pitch_r, &yaw_w_r);

    double true_hdg_rad = yaw_w_r + ctx->wander_rad;

    /* Non-singular polar grid heading extracted directly from C_we near +/-90 deg */
    double C_we[3][3];
    geo_quat_to_dcm(ctx->q_we, C_we);
    double cos_lat = hypot(C_we[0][2], C_we[1][2]);
    double grid_hdg_rad;
    if (cos_lat > IRU_MIN_COS_LAT) {
        grid_hdg_rad = (ctx->lat_rad >= 0.0) ? (true_hdg_rad - ctx->lon_rad)
                                             : (true_hdg_rad + ctx->lon_rad);
    } else {
        double pole_offset = (ctx->lat_rad >= 0.0) ? atan2(C_we[1][0], -C_we[0][0])
                                                   : atan2(C_we[1][0],  C_we[0][0]);
        grid_hdg_rad = yaw_w_r + pole_offset;
    }

    enum BLACKOUT_ZONE boz = NORMAL;
    double var = wmm_declination(ctx->cfg.wmm_model, out->lon_deg, out->lat_deg,
                                 out->alt_m, ctx->cfg.decimal_year, &boz);

    out->roll_deg         = roll_r * IRU_RAD_TO_DEG;
    out->pitch_deg        = pitch_r * IRU_RAD_TO_DEG;
    out->heading_true_deg = geo_wrap_deg_360(true_hdg_rad * IRU_RAD_TO_DEG);
    out->heading_mag_deg  = geo_wrap_deg_360(out->heading_true_deg - var);
    memcpy(out->q_bn, ctx->q_bn, sizeof(out->q_bn));

    memcpy(out->vel_ned, ctx->vel_ned, sizeof(out->vel_ned));
    out->ground_speed_mps   = hypot(ctx->vel_w[0], ctx->vel_w[1]);
    out->vertical_speed_mps = -ctx->vel_w[2];

    if (out->ground_speed_mps > 0.1) {
        out->track_true_deg = geo_wrap_deg_360(atan2(ctx->vel_ned[1], ctx->vel_ned[0]) * IRU_RAD_TO_DEG);
    } else {
        out->track_true_deg = out->heading_true_deg;
    }
    out->track_mag_deg = geo_wrap_deg_360(out->track_true_deg - var);

    memcpy(out->accel_bias, ctx->accel_bias, sizeof(out->accel_bias));
    memcpy(out->gyro_bias, ctx->gyro_bias, sizeof(out->gyro_bias));

    out->pos_h_sigma_m     = sqrt(ctx->P[0][0] + ctx->P[1][1]);
    out->pos_v_sigma_m     = sqrt(ctx->P[2][2]);
    out->heading_sigma_deg = sqrt(ctx->P[8][8]) * IRU_RAD_TO_DEG;
    out->mag_boz           = boz;
    out->wander_angle_deg  = geo_wrap_deg_360(ctx->wander_rad * IRU_RAD_TO_DEG);
    out->grid_heading_deg  = geo_wrap_deg_360(grid_hdg_rad * IRU_RAD_TO_DEG);
    return IRU_OK;
}
