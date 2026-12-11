//===-- src/iru/iru_align.c - Static Leveling, Gyrocompassing & ZUPT -*- C23 -*-===//
//
// Part of the OpenADIRU Project, under the GPLv3
// See https://www.gnu.org/licenses/gpl-3.0.en.html#license-text for license information.
//
//===----------------------------------------------------------------------===//

#include "iru_internal.h"
#include <math.h>
#include <string.h>

static constexpr double ALIGN_ZUPT_PERIOD_S = 0.2; /* 5 Hz ZUPT cadence during fine alignment */

static double align_max_d(double a, double b) {
    return (a > b) ? a : b;
}

static void mat3_mul_vec(const double M[3][3], const double v[3], double out[3]) {
    out[0] = M[0][0] * v[0] + M[0][1] * v[1] + M[0][2] * v[2];
    out[1] = M[1][0] * v[0] + M[1][1] * v[1] + M[1][2] * v[2];
    out[2] = M[2][0] * v[0] + M[2][1] * v[1] + M[2][2] * v[2];
}

void iru_align_config_default(IRU_AlignConfig *acfg, IRU_AlignMode mode) {
    if (acfg == nullptr) return;
    if (mode == IRU_ALIGN_MAG) {
        *acfg = (IRU_AlignConfig){
            .mode                     = IRU_ALIGN_MAG,
            .lat_deg                  = 0.0,
            .lon_deg                  = 0.0,
            .alt_m                    = 0.0,
            .coarse_duration_s        = 5.0,
            .fine_duration_s          = 15.0,
            .zupt_vel_sigma_mps       = 0.05,
            .max_lat_mismatch_deg     = 0.0, /* Disabled for MEMS (gyro bias >> Earth rate) */
            .max_gyrocompass_lat_deg  = 90.0,
            .motion_accel_thresh_m_s2 = 0.6,
            .motion_gyro_thresh_rad_s = 0.10,
            .has_known_heading        = false,
            .known_heading_deg        = 0.0
        };
    } else {
        *acfg = (IRU_AlignConfig){
            .mode                     = IRU_ALIGN_GYROCOMPASS,
            .lat_deg                  = 0.0,
            .lon_deg                  = 0.0,
            .alt_m                    = 0.0,
            .coarse_duration_s        = 10.0,
            .fine_duration_s          = 60.0,
            .zupt_vel_sigma_mps       = 0.02,
            .max_lat_mismatch_deg     = 3.0,  /* Authentic CHECK IRS POS latitude cross-check */
            .max_gyrocompass_lat_deg  = 82.0, /* High-latitude gyrocompassing ceiling */
            .motion_accel_thresh_m_s2 = 0.5,
            .motion_gyro_thresh_rad_s = 0.08,
            .has_known_heading        = false,
            .known_heading_deg        = 0.0
        };
    }
}

static void align_reset_coarse_accum(IRU_AlignState *al) {
    al->coarse_elapsed_s = 0.0;
    al->sum_dt           = 0.0;
    memset(al->sum_accel, 0, sizeof(al->sum_accel));
    memset(al->sum_gyro, 0, sizeof(al->sum_gyro));
    al->sum_mag_sin = 0.0;
    al->sum_mag_cos = 0.0;
    al->mag_samples = 0;
}

static void align_seed_post_coarse_covariance(IRU_Context *ctx, bool has_heading_source) {
    memset(ctx->P, 0, sizeof(ctx->P));

    double ph = 1.0;
    double pv = 1.0;
    double v0 = 0.05;
    double t0_deg = (ctx->align.cfg.mode == IRU_ALIGN_GYROCOMPASS)
                        ? align_max_d(ctx->cfg.init_tilt_sigma_deg, 0.5)
                        : align_max_d(ctx->cfg.init_tilt_sigma_deg, 2.0);
    double h0_deg;
    if (ctx->align.cfg.has_known_heading) {
        h0_deg = align_max_d(ctx->cfg.init_heading_sigma_deg, 1.0);
    } else if (ctx->align.cfg.mode == IRU_ALIGN_GYROCOMPASS) {
        h0_deg = align_max_d(ctx->cfg.init_heading_sigma_deg, 3.0);
    } else if (has_heading_source) {
        h0_deg = align_max_d(ctx->cfg.init_heading_sigma_deg, 5.0);
    } else {
        h0_deg = 45.0;
    }

    double t0 = t0_deg * IRU_DEG_TO_RAD;
    double h0 = h0_deg * IRU_DEG_TO_RAD;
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
}

int iru_align_init(IRU_Context *ctx, const IRU_Config *cfg, const IRU_AlignConfig *acfg) {
    if (ctx == nullptr || acfg == nullptr) return IRU_ERR_NULL_ARG;
    if (!isfinite(acfg->lat_deg) || !isfinite(acfg->lon_deg) || !isfinite(acfg->alt_m)) {
        return IRU_ERR_INVALID_DATA;
    }
    if (fabs(acfg->lat_deg) > 90.0) return IRU_ERR_INVALID_DATA;

    IRU_AlignConfig norm = *acfg;
    if (norm.coarse_duration_s <= 0.0) {
        norm.coarse_duration_s = (norm.mode == IRU_ALIGN_MAG) ? 5.0 : 10.0;
    }
    if (norm.fine_duration_s < 0.0) {
        norm.fine_duration_s = 0.0;
    }
    if (norm.zupt_vel_sigma_mps <= 0.0) {
        norm.zupt_vel_sigma_mps = (norm.mode == IRU_ALIGN_MAG) ? 0.05 : 0.02;
    }
    if (norm.max_gyrocompass_lat_deg <= 0.0 || norm.max_gyrocompass_lat_deg > 90.0) {
        norm.max_gyrocompass_lat_deg = 82.0;
    }

    if (norm.mode == IRU_ALIGN_GYROCOMPASS && !norm.has_known_heading &&
        fabs(norm.lat_deg) > norm.max_gyrocompass_lat_deg) {
        return IRU_ERR_HIGH_LATITUDE;
    }

    IRU_InitState seed = {
        .timestamp_us = 0,
        .lat_deg      = norm.lat_deg,
        .lon_deg      = norm.lon_deg,
        .alt_m        = norm.alt_m,
        .vel_ned      = {0.0, 0.0, 0.0},
        .roll_deg     = 0.0,
        .pitch_deg    = 0.0,
        .heading_deg  = norm.has_known_heading ? norm.known_heading_deg : 0.0
    };
    int rc = iru_init(ctx, cfg, &seed);
    if (rc != IRU_OK) return rc;

    ctx->status      = IRU_STATUS_ALIGNING;
    ctx->align       = (IRU_AlignState){};
    ctx->align.cfg   = norm;
    ctx->align.stage = IRU_ALIGN_STAGE_COARSE;
    return IRU_OK;
}

static int align_finish_coarse(IRU_Context *ctx) {
    IRU_AlignState *al = &ctx->align;
    double inv_t = (al->sum_dt > 0.0) ? (1.0 / al->sum_dt) : 0.0;
    if (inv_t <= 0.0) return IRU_ERR_INVALID_DATA;

    double f_mean[3] = {
        al->sum_accel[0] * inv_t,
        al->sum_accel[1] * inv_t,
        al->sum_accel[2] * inv_t
    };
    double w_mean[3] = {
        al->sum_gyro[0] * inv_t,
        al->sum_gyro[1] * inv_t,
        al->sum_gyro[2] * inv_t
    };

    /*
     * 1. Analytic gravity leveling in FRD body frame:
     *    f_b = g * [sin(pitch), -cos(pitch)*sin(roll), -cos(pitch)*cos(roll)]^T
     */
    double f_norm = sqrt(f_mean[0] * f_mean[0] + f_mean[1] * f_mean[1] + f_mean[2] * f_mean[2]);
    if (f_norm < 1.0) return IRU_ERR_INVALID_DATA;

    double roll_rad  = atan2(-f_mean[1], -f_mean[2]);
    double pitch_rad = atan2(f_mean[0], hypot(f_mean[1], f_mean[2]));

    /*
     * 2. Level mean gyro into horizontal frame h: C_bh = R_y(pitch) * R_x(roll).
     *    omega_h = [w_e*cos(lat)*cos(psi), -w_e*cos(lat)*sin(psi), -w_e*sin(lat)]^T
     */
    double q_bh[4], C_bh[3][3], w_h[3];
    geo_euler_to_quat(roll_rad, pitch_rad, 0.0, q_bh);
    geo_quat_to_dcm(q_bh, C_bh);
    mat3_mul_vec(C_bh, w_mean, w_h);

    double w_horiz = hypot(w_h[0], w_h[1]);
    double w_total = hypot(w_horiz, w_h[2]);

    double heading_rad = 0.0;
    bool has_heading_source = false;

    if (al->cfg.mode == IRU_ALIGN_GYROCOMPASS) {
        if (w_total > 1.0e-7) {
            al->has_estimated_lat = true;
            al->estimated_lat_deg = atan2(-w_h[2], w_horiz) * IRU_RAD_TO_DEG;
            al->lat_residual_deg  = al->estimated_lat_deg - al->cfg.lat_deg;
            if (al->cfg.max_lat_mismatch_deg > 0.0 &&
                fabs(al->lat_residual_deg) > al->cfg.max_lat_mismatch_deg) {
                al->lat_mismatch = true;
            } else {
                al->lat_mismatch = false;
            }
        }
        if (al->cfg.has_known_heading) {
            heading_rad = geo_wrap_deg_360(al->cfg.known_heading_deg) * IRU_DEG_TO_RAD;
            has_heading_source = true;
        } else if (w_horiz > 1.0e-8) {
            heading_rad = geo_wrap_rad_2pi(atan2(-w_h[1], w_h[0]));
            has_heading_source = true;
        }
    } else {
        if (al->cfg.has_known_heading) {
            heading_rad = geo_wrap_deg_360(al->cfg.known_heading_deg) * IRU_DEG_TO_RAD;
            has_heading_source = true;
        } else if (al->mag_samples > 0u) {
            heading_rad = geo_wrap_rad_2pi(atan2(al->sum_mag_sin, al->sum_mag_cos));
            has_heading_source = true;
        }
    }

    /* Seed navigation quaternion & position at entered station */
    double lat_rad = al->cfg.lat_deg * IRU_DEG_TO_RAD;
    double lon_rad = geo_wrap_rad_pi(al->cfg.lon_deg * IRU_DEG_TO_RAD);
    iru_build_q_we(lat_rad, lon_rad, 0.0, ctx->q_we);
    memset(ctx->vel_w, 0, sizeof(ctx->vel_w));
    ctx->alt_m = al->cfg.alt_m;
    geo_euler_to_quat(roll_rad, pitch_rad, heading_rad, ctx->q_bw);
    ctx->has_prev_delta = false;
    iru_sync_derived_state(ctx);

    align_seed_post_coarse_covariance(ctx, has_heading_source);

    /* Authentic CHECK IRS POS gate: block transition to NAV on latitude mismatch */
    if (al->lat_mismatch) {
        align_reset_coarse_accum(al);
        return IRU_ERR_LAT_MISMATCH;
    }

    if (al->cfg.fine_duration_s <= 0.0) {
        al->stage   = IRU_ALIGN_STAGE_COMPLETE;
        ctx->status = IRU_STATUS_NAV;
    } else {
        al->stage          = IRU_ALIGN_STAGE_FINE;
        al->fine_elapsed_s = 0.0;
        al->zupt_accum_s   = 0.0;
    }
    return IRU_OK;
}

static void align_apply_zupt(IRU_Context *ctx) {
    double saved_gate = ctx->cfg.innovation_gate_sigma;
    ctx->cfg.innovation_gate_sigma = 0.0;

    double dx[IRU_ESKF_DIM] = {};

    /* 1. Zero-Velocity Update (ZUPT) in wander frame -> observes tilt & heading via Earth rate */
    double v_sig = ctx->align.cfg.zupt_vel_sigma_mps;
    for (int i = 0; i < 3; ++i) {
        (void)iru_eskf_scalar_update(ctx, 3 + i, -ctx->vel_w[i], v_sig, dx);
    }

    /* 2. Stationary station-keeping position constraint (prevents position random walk) */
    double C_we[3][3];
    geo_quat_to_dcm(ctx->q_we, C_we);
    double ref_lat = ctx->align.cfg.lat_deg * IRU_DEG_TO_RAD;
    double ref_lon = geo_wrap_rad_pi(ctx->align.cfg.lon_deg * IRU_DEG_TO_RAD);
    double rx_w = 0.0, ry_w = 0.0;
    iru_horiz_residual_w(C_we, ctx->lat_rad, ctx->alt_m, ref_lat, ref_lon, &rx_w, &ry_w);
    double rz_w = -(ctx->align.cfg.alt_m - ctx->alt_m);

    (void)iru_eskf_scalar_update(ctx, 0, rx_w, 0.5, dx);
    (void)iru_eskf_scalar_update(ctx, 1, ry_w, 0.5, dx);
    (void)iru_eskf_scalar_update(ctx, 2, rz_w, 0.5, dx);

    iru_eskf_inject_error(ctx, dx);
    ctx->cfg.innovation_gate_sigma = saved_gate;
}

int iru_align_feed_imu(IRU_Context *ctx, const IRU_ImuSample *imu) {
    if (ctx == nullptr || imu == nullptr) return IRU_ERR_NULL_ARG;
    if (ctx->status == IRU_STATUS_UNINITIALIZED) return IRU_ERR_NOT_INITIALIZED;
    if (ctx->status != IRU_STATUS_ALIGNING) {
        return iru_feed_imu(ctx, imu);
    }

    for (int i = 0; i < 3; ++i) {
        if (!isfinite(imu->gyro[i]) || !isfinite(imu->accel[i])) {
            return IRU_ERR_INVALID_DATA;
        }
    }

    IRU_AlignState *al = &ctx->align;

    if (al->stage == IRU_ALIGN_STAGE_COARSE) {
        double dt = imu->dt_s;
        if (dt <= 0.0) {
            if (!ctx->has_imu_time) {
                ctx->last_imu_us  = imu->timestamp_us;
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
        ctx->last_imu_us  = imu->timestamp_us;
        ctx->has_imu_time = true;

        double rate_g[3], rate_a[3], inc_g[3], inc_a[3];
        if (imu->mode == IRU_IMU_MODE_DELTA) {
            double inv_dt = 1.0 / dt;
            for (int i = 0; i < 3; ++i) {
                inc_g[i]  = imu->gyro[i];
                inc_a[i]  = imu->accel[i];
                rate_g[i] = imu->gyro[i] * inv_dt;
                rate_a[i] = imu->accel[i] * inv_dt;
            }
        } else {
            for (int i = 0; i < 3; ++i) {
                rate_g[i] = imu->gyro[i];
                rate_a[i] = imu->accel[i];
                inc_g[i]  = imu->gyro[i] * dt;
                inc_a[i]  = imu->accel[i] * dt;
            }
        }

        /* Excess tarmac motion check (pushback / taxiing resets coarse accumulator) */
        double g_ref  = geo_wgs84_gravity(al->cfg.lat_deg * IRU_DEG_TO_RAD, al->cfg.alt_m);
        double a_norm = sqrt(rate_a[0] * rate_a[0] + rate_a[1] * rate_a[1] + rate_a[2] * rate_a[2]);
        double w_norm = sqrt(rate_g[0] * rate_g[0] + rate_g[1] * rate_g[1] + rate_g[2] * rate_g[2]);

        bool accel_motion = (al->cfg.motion_accel_thresh_m_s2 > 0.0) &&
                            (fabs(a_norm - g_ref) > al->cfg.motion_accel_thresh_m_s2);
        bool gyro_motion  = (al->cfg.motion_gyro_thresh_rad_s > 0.0) &&
                            (w_norm > al->cfg.motion_gyro_thresh_rad_s);
        if (accel_motion || gyro_motion) {
            al->motion_detected = true;
            ++al->motion_restarts;
            align_reset_coarse_accum(al);
            return IRU_ERR_MOTION_DETECTED;
        }
        al->motion_detected = false;

        for (int i = 0; i < 3; ++i) {
            al->sum_accel[i] += inc_a[i];
            al->sum_gyro[i]  += inc_g[i];
        }
        al->sum_dt           += dt;
        al->coarse_elapsed_s += dt;

        /* Update live coarse attitude preview so iru_align_get_status reflects progress */
        if (al->sum_dt > 0.0) {
            double inv_t = 1.0 / al->sum_dt;
            double f_m[3] = {al->sum_accel[0] * inv_t, al->sum_accel[1] * inv_t, al->sum_accel[2] * inv_t};
            double f_n = sqrt(f_m[0] * f_m[0] + f_m[1] * f_m[1] + f_m[2] * f_m[2]);
            if (f_n > 1.0) {
                double roll_r  = atan2(-f_m[1], -f_m[2]);
                double pitch_r = atan2(f_m[0], hypot(f_m[1], f_m[2]));
                double hdg_r   = 0.0;
                if (al->cfg.has_known_heading) {
                    hdg_r = geo_wrap_deg_360(al->cfg.known_heading_deg) * IRU_DEG_TO_RAD;
                } else if (al->cfg.mode == IRU_ALIGN_GYROCOMPASS) {
                    double q_bh[4], C_bh[3][3], w_h[3];
                    double w_m[3] = {al->sum_gyro[0] * inv_t, al->sum_gyro[1] * inv_t, al->sum_gyro[2] * inv_t};
                    geo_euler_to_quat(roll_r, pitch_r, 0.0, q_bh);
                    geo_quat_to_dcm(q_bh, C_bh);
                    mat3_mul_vec(C_bh, w_m, w_h);
                    if (hypot(w_h[0], w_h[1]) > 1.0e-8) {
                        hdg_r = geo_wrap_rad_2pi(atan2(-w_h[1], w_h[0]));
                    }
                } else if (al->mag_samples > 0u) {
                    hdg_r = geo_wrap_rad_2pi(atan2(al->sum_mag_sin, al->sum_mag_cos));
                }
                geo_euler_to_quat(roll_r, pitch_r, hdg_r, ctx->q_bw);
                iru_sync_derived_state(ctx);
            }
        }

        if (al->coarse_elapsed_s + 1.0e-9 >= al->cfg.coarse_duration_s) {
            return align_finish_coarse(ctx);
        }
        return IRU_OK;
    }

    if (al->stage == IRU_ALIGN_STAGE_FINE) {
        uint64_t prev_ts = ctx->last_imu_us;
        bool had_time    = ctx->has_imu_time;
        int rc = iru_feed_imu(ctx, imu);
        if (rc != IRU_OK) return rc;

        double step_dt = imu->dt_s;
        if (step_dt <= 0.0 && had_time && imu->timestamp_us > prev_ts) {
            step_dt = (double)(imu->timestamp_us - prev_ts) * 1.0e-6;
        }
        if (step_dt < 0.0) step_dt = 0.0;

        al->fine_elapsed_s += step_dt;
        al->zupt_accum_s   += step_dt;

        if (al->zupt_accum_s + 1.0e-9 >= ALIGN_ZUPT_PERIOD_S) {
            al->zupt_accum_s = 0.0;
            align_apply_zupt(ctx);
        }

        if (al->fine_elapsed_s + 1.0e-9 >= al->cfg.fine_duration_s) {
            if (al->zupt_accum_s > 1.0e-6) {
                align_apply_zupt(ctx);
            }
            /* Re-anchor cleanly at exact station position with zero velocity & transition to NAV */
            double ref_lat = al->cfg.lat_deg * IRU_DEG_TO_RAD;
            double ref_lon = geo_wrap_rad_pi(al->cfg.lon_deg * IRU_DEG_TO_RAD);
            iru_build_q_we(ref_lat, ref_lon, ctx->wander_rad, ctx->q_we);
            memset(ctx->vel_w, 0, sizeof(ctx->vel_w));
            ctx->alt_m = al->cfg.alt_m;
            iru_sync_derived_state(ctx);

            al->stage   = IRU_ALIGN_STAGE_COMPLETE;
            ctx->status = IRU_STATUS_NAV;
        }
        return IRU_OK;
    }

    return IRU_OK;
}

int iru_align_feed_mag(IRU_Context *ctx, const IRU_MagSample *mag) {
    if (ctx == nullptr || mag == nullptr) return IRU_ERR_NULL_ARG;
    if (ctx->status == IRU_STATUS_UNINITIALIZED) return IRU_ERR_NOT_INITIALIZED;
    if (!isfinite(mag->heading_mag_deg)) return IRU_ERR_INVALID_DATA;

    if (ctx->status == IRU_STATUS_ALIGNING && ctx->align.stage == IRU_ALIGN_STAGE_COARSE) {
        WMM_Result res = {};
        if (wmm_compute(ctx->cfg.wmm_model, ctx->align.cfg.lat_deg, ctx->align.cfg.lon_deg,
                        ctx->align.cfg.alt_m, ctx->cfg.decimal_year, &res) != WMM_OK ||
            res.boz == UNRELIABLE) {
            return IRU_ERR_OUTLIER_REJECTED;
        }
        double true_rad = geo_wrap_deg_360(mag->heading_mag_deg + res.declination_deg) * IRU_DEG_TO_RAD;
        ctx->align.sum_mag_sin += sin(true_rad);
        ctx->align.sum_mag_cos += cos(true_rad);
        ++ctx->align.mag_samples;
        return IRU_OK;
    }

    return iru_feed_mag(ctx, mag);
}

int iru_align_get_status(const IRU_Context *ctx, IRU_AlignStatus *out) {
    if (ctx == nullptr || out == nullptr) return IRU_ERR_NULL_ARG;
    if (ctx->status == IRU_STATUS_UNINITIALIZED) return IRU_ERR_NOT_INITIALIZED;

    const IRU_AlignState *al = &ctx->align;
    double total_dur = al->cfg.coarse_duration_s + al->cfg.fine_duration_s;
    double elapsed   = al->coarse_elapsed_s + al->fine_elapsed_s;
    double progress  = 0.0;
    if (al->stage == IRU_ALIGN_STAGE_COMPLETE) {
        progress = 1.0;
    } else if (total_dur > 0.0) {
        progress = iru_clamp(elapsed / total_dur, 0.0, 1.0);
    }

    double roll_r = 0.0, pitch_r = 0.0, yaw_w_r = 0.0;
    geo_quat_to_euler(ctx->q_bw, &roll_r, &pitch_r, &yaw_w_r);

    *out = (IRU_AlignStatus){
        .stage             = al->stage,
        .progress          = progress,
        .elapsed_s         = elapsed,
        .roll_deg          = roll_r * IRU_RAD_TO_DEG,
        .pitch_deg         = pitch_r * IRU_RAD_TO_DEG,
        .heading_true_deg  = geo_wrap_deg_360((yaw_w_r + ctx->wander_rad) * IRU_RAD_TO_DEG),
        .heading_sigma_deg = sqrt(ctx->P[8][8]) * IRU_RAD_TO_DEG,
        .has_estimated_lat = al->has_estimated_lat,
        .estimated_lat_deg = al->estimated_lat_deg,
        .lat_residual_deg  = al->lat_residual_deg,
        .lat_mismatch      = al->lat_mismatch,
        .motion_detected   = al->motion_detected,
        .motion_restarts   = al->motion_restarts
    };
    return IRU_OK;
}
