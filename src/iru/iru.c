//===-- src/iru/iru.c - IRU lifecycle, aiding & output API ------*- C17 -*-===//
//
// Part of the OpenADIRU Project, under the GPLv3
// See https://www.gnu.org/licenses/gpl-3.0.en.html#license-text for license information.
//
//===----------------------------------------------------------------------===//

#include "iru_internal.h"
#include <math.h>
#include <string.h>

/* -------------------------------------------------------------------------- */
/* WMM declination & heading helpers                                          */
/* -------------------------------------------------------------------------- */

static double wmm_declination(const WMM_Model *model,
                              double longitude_deg,
                              double latitude_deg,
                              double alt_m,
                              double decimal_year,
                              enum BLACKOUT_ZONE *boz_out) {
    WMM_Result res;
    if (wmm_compute(model, latitude_deg, longitude_deg, alt_m, decimal_year, &res) != WMM_OK) {
        if (boz_out) *boz_out = UNRELIABLE;
        return 0.0;
    }
    if (boz_out) *boz_out = res.boz;
    return res.declination_deg;
}

enum BLACKOUT_ZONE iru_get_boz(double longitude_deg, double latitude_deg) {
    enum BLACKOUT_ZONE boz = NORMAL;
    (void)wmm_declination(NULL, longitude_deg, latitude_deg, 0.0, 2025.0, &boz);
    return boz;
}

double iru_get_magnetic_offset_ex(double longitude_deg, double latitude_deg,
                                  double alt_m, double decimal_year) {
    return wmm_declination(NULL, longitude_deg, latitude_deg, alt_m, decimal_year, NULL);
}

double iru_get_magnetic_offset(double longitude_deg, double latitude_deg) {
    return wmm_declination(NULL, longitude_deg, latitude_deg, 0.0, 2025.0, NULL);
}

double iru_get_true_heading(double longitude_deg, double latitude_deg, double magnetic_heading_deg) {
    double variation = iru_get_magnetic_offset(longitude_deg, latitude_deg);
    return geo_wrap_deg_360(magnetic_heading_deg + variation);
}

double iru_get_magnetic_heading(double longitude_deg, double latitude_deg, double true_heading_deg) {
    double variation = iru_get_magnetic_offset(longitude_deg, latitude_deg);
    return geo_wrap_deg_360(true_heading_deg - variation);
}

/* -------------------------------------------------------------------------- */
/* Presets & initialization                                                   */
/* -------------------------------------------------------------------------- */

void iru_config_default_rlg(IRU_Config *cfg) {
    if (!cfg) return;
    memset(cfg, 0, sizeof(*cfg));

    cfg->gyro_noise_rad_s_sqrthz    = 1.5e-6;
    cfg->accel_noise_m_s2_sqrthz    = 5.0e-4;
    cfg->gyro_bias_rw_rad_s2_sqrthz = 1.0e-8;
    cfg->accel_bias_rw_m_s3_sqrthz  = 5.0e-6;

    cfg->gyro_bias_tau_s  = 3600.0;
    cfg->accel_bias_tau_s = 3600.0;

    cfg->default_gnss_h_acc_m        = 2.5;
    cfg->default_gnss_v_acc_m        = 4.0;
    cfg->default_gnss_vel_acc_mps    = 0.15;
    cfg->default_mag_heading_acc_deg = 3.0;

    cfg->init_pos_h_sigma_m         = 5.0;
    cfg->init_pos_v_sigma_m         = 8.0;
    cfg->init_vel_sigma_mps         = 0.5;
    cfg->init_tilt_sigma_deg        = 0.2;
    cfg->init_heading_sigma_deg     = 1.0;
    cfg->init_accel_bias_sigma_m_s2 = 5.0e-3;
    cfg->init_gyro_bias_sigma_rad_s = 5.0e-6;

    cfg->gnss_timeout_s        = 5.0;
    cfg->innovation_gate_sigma = 0.0;
    cfg->decimal_year          = 2025.0;
    cfg->wmm_model             = NULL;
}

void iru_config_default_mems(IRU_Config *cfg) {
    if (!cfg) return;
    memset(cfg, 0, sizeof(*cfg));

    cfg->gyro_noise_rad_s_sqrthz    = 1.5e-3;
    cfg->accel_noise_m_s2_sqrthz    = 1.5e-2;
    cfg->gyro_bias_rw_rad_s2_sqrthz = 1.0e-5;
    cfg->accel_bias_rw_m_s3_sqrthz  = 5.0e-4;

    cfg->gyro_bias_tau_s  = 600.0;
    cfg->accel_bias_tau_s = 600.0;

    cfg->default_gnss_h_acc_m        = 3.0;
    cfg->default_gnss_v_acc_m        = 5.0;
    cfg->default_gnss_vel_acc_mps    = 0.25;
    cfg->default_mag_heading_acc_deg = 3.0;

    cfg->init_pos_h_sigma_m         = 10.0;
    cfg->init_pos_v_sigma_m         = 15.0;
    cfg->init_vel_sigma_mps         = 1.0;
    cfg->init_tilt_sigma_deg        = 2.0;
    cfg->init_heading_sigma_deg     = 5.0;
    cfg->init_accel_bias_sigma_m_s2 = 0.1;
    cfg->init_gyro_bias_sigma_rad_s = 2.0e-3;

    cfg->gnss_timeout_s        = 5.0;
    cfg->innovation_gate_sigma = 0.0;
    cfg->decimal_year          = 2025.0;
    cfg->wmm_model             = NULL;
}

int iru_init(IRU_Context *ctx, const IRU_Config *cfg, const IRU_InitState *init) {
    if (!ctx || !init) return IRU_ERR_NULL_ARG;
    if (!isfinite(init->lat_deg) || !isfinite(init->lon_deg) || !isfinite(init->alt_m)) {
        return IRU_ERR_INVALID_DATA;
    }

    memset(ctx, 0, sizeof(*ctx));
    if (cfg) {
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
                                     init->alt_m, ctx->cfg.decimal_year, NULL);
        true_heading_deg = geo_wrap_deg_360(init->heading_deg + var);
    }

    ctx->lat_rad = iru_clamp(init->lat_deg, -89.9999, 89.9999) * IRU_DEG_TO_RAD;
    ctx->lon_rad = geo_wrap_rad_pi(init->lon_deg * IRU_DEG_TO_RAD);
    ctx->alt_m   = init->alt_m;

    memcpy(ctx->vel_ned, init->vel_ned, sizeof(ctx->vel_ned));
    geo_euler_to_quat(init->roll_deg * IRU_DEG_TO_RAD,
                      init->pitch_deg * IRU_DEG_TO_RAD,
                      true_heading_deg * IRU_DEG_TO_RAD,
                      ctx->q_bn);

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

/* -------------------------------------------------------------------------- */
/* Measurement aiding updates (GNSS, optional Mag, optional Baro)             */
/* -------------------------------------------------------------------------- */

int iru_feed_gnss(IRU_Context *ctx, const IRU_GnssSample *gnss) {
    if (!ctx || !gnss) return IRU_ERR_NULL_ARG;
    if (ctx->status == IRU_STATUS_UNINITIALIZED) return IRU_ERR_NOT_INITIALIZED;
    if (gnss->valid_flags == 0) return IRU_ERR_INVALID_DATA;

    double rm, rn;
    geo_wgs84_radii(ctx->lat_rad, &rm, &rn);
    double cos_lat = cos(ctx->lat_rad);
    if (fabs(cos_lat) < IRU_MIN_COS_LAT) {
        cos_lat = (cos_lat >= 0.0) ? IRU_MIN_COS_LAT : -IRU_MIN_COS_LAT;
    }

    double dx[IRU_ESKF_DIM];
    memset(dx, 0, sizeof(dx));
    int any_applied = 0;

    if (gnss->valid_flags & IRU_GNSS_HAS_POS) {
        double h_sigma = (gnss->h_acc_m > 0.0) ? gnss->h_acc_m : ctx->cfg.default_gnss_h_acc_m;
        double dlat = gnss->lat_deg * IRU_DEG_TO_RAD - ctx->lat_rad;
        double dlon = geo_wrap_rad_pi(gnss->lon_deg * IRU_DEG_TO_RAD - ctx->lon_rad);
        if (iru_eskf_scalar_update(ctx, 0, (rm + ctx->alt_m) * dlat, h_sigma, dx) == IRU_OK) any_applied = 1;
        if (iru_eskf_scalar_update(ctx, 1, (rn + ctx->alt_m) * cos_lat * dlon, h_sigma, dx) == IRU_OK) any_applied = 1;
    }

    if (gnss->valid_flags & IRU_GNSS_HAS_ALT) {
        double v_sigma = (gnss->v_acc_m > 0.0) ? gnss->v_acc_m : ctx->cfg.default_gnss_v_acc_m;
        if (iru_eskf_scalar_update(ctx, 2, -(gnss->alt_m - ctx->alt_m), v_sigma, dx) == IRU_OK) any_applied = 1;
    }

    if (gnss->valid_flags & IRU_GNSS_HAS_VEL) {
        double vel_sigma = (gnss->vel_acc_mps > 0.0) ? gnss->vel_acc_mps : ctx->cfg.default_gnss_vel_acc_mps;
        for (int i = 0; i < 3; ++i) {
            if (iru_eskf_scalar_update(ctx, 3 + i, gnss->vel_ned[i] - ctx->vel_ned[i], vel_sigma, dx) == IRU_OK) {
                any_applied = 1;
            }
        }
    } else if (gnss->valid_flags & IRU_GNSS_HAS_TRACK) {
        double vel_sigma = (gnss->vel_acc_mps > 0.0) ? gnss->vel_acc_mps : ctx->cfg.default_gnss_vel_acc_mps;
        double trk_rad = gnss->track_true_deg * IRU_DEG_TO_RAD;
        double vn_meas = gnss->ground_speed_mps * cos(trk_rad);
        double ve_meas = gnss->ground_speed_mps * sin(trk_rad);
        if (iru_eskf_scalar_update(ctx, 3, vn_meas - ctx->vel_ned[0], vel_sigma, dx) == IRU_OK) any_applied = 1;
        if (iru_eskf_scalar_update(ctx, 4, ve_meas - ctx->vel_ned[1], vel_sigma, dx) == IRU_OK) any_applied = 1;
    }

    if (!any_applied) return IRU_ERR_OUTLIER_REJECTED;

    iru_eskf_inject_error(ctx, dx);
    ctx->last_gnss_us = gnss->timestamp_us;
    ctx->has_gnss_fix = true;
    ctx->status       = IRU_STATUS_NAV;
    return IRU_OK;
}

int iru_feed_mag(IRU_Context *ctx, const IRU_MagSample *mag) {
    if (!ctx || !mag) return IRU_ERR_NULL_ARG;
    if (ctx->status == IRU_STATUS_UNINITIALIZED) return IRU_ERR_NOT_INITIALIZED;

    double lon_deg = ctx->lon_rad * IRU_RAD_TO_DEG;
    double lat_deg = ctx->lat_rad * IRU_RAD_TO_DEG;
    enum BLACKOUT_ZONE boz = NORMAL;
    double var = wmm_declination(ctx->cfg.wmm_model, lon_deg, lat_deg,
                                 ctx->alt_m, ctx->cfg.decimal_year, &boz);
    if (boz == UNRELIABLE) return IRU_ERR_OUTLIER_REJECTED;

    double true_hdg_rad = geo_wrap_deg_360(mag->heading_mag_deg + var) * IRU_DEG_TO_RAD;
    double yaw_est_rad = 0.0;
    geo_quat_to_euler(ctx->q_bn, NULL, NULL, &yaw_est_rad);

    double r_yaw = geo_wrap_rad_pi(true_hdg_rad - yaw_est_rad);
    double acc_deg = (mag->heading_acc_deg > 0.0) ? mag->heading_acc_deg : ctx->cfg.default_mag_heading_acc_deg;

    double dx[IRU_ESKF_DIM];
    memset(dx, 0, sizeof(dx));
    int rc = iru_eskf_scalar_update(ctx, 8, r_yaw, acc_deg * IRU_DEG_TO_RAD, dx);
    if (rc != IRU_OK) return rc;

    iru_eskf_inject_error(ctx, dx);
    return IRU_OK;
}

int iru_feed_baro_alt(IRU_Context *ctx, uint64_t timestamp_us, double alt_m, double acc_m) {
    (void)timestamp_us;
    if (!ctx) return IRU_ERR_NULL_ARG;
    if (ctx->status == IRU_STATUS_UNINITIALIZED) return IRU_ERR_NOT_INITIALIZED;

    double sigma = (acc_m > 0.0) ? acc_m : ctx->cfg.default_gnss_v_acc_m;
    double dx[IRU_ESKF_DIM];
    memset(dx, 0, sizeof(dx));
    int rc = iru_eskf_scalar_update(ctx, 2, -(alt_m - ctx->alt_m), sigma, dx);
    if (rc != IRU_OK) return rc;

    iru_eskf_inject_error(ctx, dx);
    return IRU_OK;
}

/* -------------------------------------------------------------------------- */
/* Output snapshot                                                            */
/* -------------------------------------------------------------------------- */

int iru_get_output(const IRU_Context *ctx, IRU_Output *out) {
    if (!ctx || !out) return IRU_ERR_NULL_ARG;
    if (ctx->status == IRU_STATUS_UNINITIALIZED) return IRU_ERR_NOT_INITIALIZED;

    memset(out, 0, sizeof(*out));
    out->timestamp_us = ctx->last_imu_us;
    out->status       = ctx->status;
    out->lat_deg      = ctx->lat_rad * IRU_RAD_TO_DEG;
    out->lon_deg      = ctx->lon_rad * IRU_RAD_TO_DEG;
    out->alt_m        = ctx->alt_m;

    double roll_r, pitch_r, yaw_r;
    geo_quat_to_euler(ctx->q_bn, &roll_r, &pitch_r, &yaw_r);

    enum BLACKOUT_ZONE boz = NORMAL;
    double var = wmm_declination(ctx->cfg.wmm_model, out->lon_deg, out->lat_deg,
                                 out->alt_m, ctx->cfg.decimal_year, &boz);

    out->roll_deg         = roll_r * IRU_RAD_TO_DEG;
    out->pitch_deg        = pitch_r * IRU_RAD_TO_DEG;
    out->heading_true_deg = geo_wrap_deg_360(yaw_r * IRU_RAD_TO_DEG);
    out->heading_mag_deg  = geo_wrap_deg_360(out->heading_true_deg - var);
    memcpy(out->q_bn, ctx->q_bn, sizeof(out->q_bn));

    memcpy(out->vel_ned, ctx->vel_ned, sizeof(out->vel_ned));
    out->ground_speed_mps   = hypot(ctx->vel_ned[0], ctx->vel_ned[1]);
    out->vertical_speed_mps = -ctx->vel_ned[2];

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
    return IRU_OK;
}
