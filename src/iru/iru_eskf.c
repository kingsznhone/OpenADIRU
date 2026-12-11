//===-- src/iru/iru_eskf.c - 15-state Wander-Azimuth ESKF core --*- C23 -*-===//
//
// Part of the OpenADIRU Project, under the GPLv3
// See https://www.gnu.org/licenses/gpl-3.0.en.html#license-text for license information.
//
//===----------------------------------------------------------------------===//

#include "iru_internal.h"
#include <math.h>
#include <string.h>

static void set_skew_block(double M[IRU_ESKF_DIM][IRU_ESKF_DIM],
                           int r0, int c0, const double v[3], double scale) {
    M[r0 + 0][c0 + 0] = 0.0;
    M[r0 + 0][c0 + 1] = -v[2] * scale;
    M[r0 + 0][c0 + 2] =  v[1] * scale;
    M[r0 + 1][c0 + 0] =  v[2] * scale;
    M[r0 + 1][c0 + 1] = 0.0;
    M[r0 + 1][c0 + 2] = -v[0] * scale;
    M[r0 + 2][c0 + 0] = -v[1] * scale;
    M[r0 + 2][c0 + 1] =  v[0] * scale;
    M[r0 + 2][c0 + 2] = 0.0;
}

void iru_eskf_propagate_covariance(IRU_Context *ctx,
                                   const double C_bw[3][3],
                                   const double f_w[3],
                                   const double omega_ie_w[3],
                                   const double omega_ew_w[3],
                                   double inv_rxx, double inv_ryy, double inv_rxy,
                                   double rm, double rn, double g,
                                   double dt) {
    double F[IRU_ESKF_DIM][IRU_ESKF_DIM] = {};
    double Phi[IRU_ESKF_DIM][IRU_ESKF_DIM];
    double tmp[IRU_ESKF_DIM][IRU_ESKF_DIM];

    double rm_h = rm + ctx->alt_m;
    double rn_h = rn + ctx->alt_m;
    double r_avg = sqrt(rm_h * rn_h);

    /* dp_w/dt = dv_w - omega_ew_w x dp_w */
    set_skew_block(F, 0, 0, omega_ew_w, -1.0);
    F[0][3] = 1.0;
    F[1][4] = 1.0;
    F[2][5] = 1.0;

    /* dv_w/dt: gravity gradient, Coriolis, attitude coupling, accel bias */
    F[5][2] = 2.0 * g / r_avg;

    double cor_w[3] = {
        2.0 * omega_ie_w[0] + omega_ew_w[0],
        2.0 * omega_ie_w[1] + omega_ew_w[1],
        2.0 * omega_ie_w[2] + omega_ew_w[2]
    };
    set_skew_block(F, 3, 3, cor_w, -1.0);
    set_skew_block(F, 3, 6, f_w, -1.0);

    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            F[3 + i][9 + j] = -C_bw[i][j];
        }
    }

    /*
     * dpsi_w/dt: Free-azimuth Schuler coupling (omega_ew_w[2] == 0 everywhere ->
     * NO tan(lat) term in F[8][*], completely non-singular over +/-90 deg poles).
     */
    F[6][3] = -inv_rxy;
    F[6][4] = -inv_ryy;
    F[7][3] =  inv_rxx;
    F[7][4] =  inv_rxy;

    double omega_iw[3] = {
        omega_ie_w[0] + omega_ew_w[0],
        omega_ie_w[1] + omega_ew_w[1],
        omega_ie_w[2] + omega_ew_w[2]
    };
    set_skew_block(F, 6, 6, omega_iw, -1.0);

    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            F[6 + i][12 + j] = -C_bw[i][j];
        }
    }

    /* Optional Gauss-Markov bias correlation decay */
    if (ctx->cfg.accel_bias_tau_s > 0.0) {
        double inv_ta = -1.0 / ctx->cfg.accel_bias_tau_s;
        F[9][9] = F[10][10] = F[11][11] = inv_ta;
    }
    if (ctx->cfg.gyro_bias_tau_s > 0.0) {
        double inv_tg = -1.0 / ctx->cfg.gyro_bias_tau_s;
        F[12][12] = F[13][13] = F[14][14] = inv_tg;
    }

    /* 2nd-order discrete transition: Phi = I + F*dt + 0.5*F^2*dt^2 */
    double half_dt2 = 0.5 * dt * dt;
    for (int i = 0; i < IRU_ESKF_DIM; ++i) {
        for (int j = 0; j < IRU_ESKF_DIM; ++j) {
            double f2 = 0.0;
            for (int k = 0; k < IRU_ESKF_DIM; ++k) {
                f2 += F[i][k] * F[k][j];
            }
            Phi[i][j] = (i == j ? 1.0 : 0.0) + F[i][j] * dt + half_dt2 * f2;
        }
    }

    /* P = Phi * P * Phi^T + Q_d */
    for (int i = 0; i < IRU_ESKF_DIM; ++i) {
        for (int j = 0; j < IRU_ESKF_DIM; ++j) {
            double sum = 0.0;
            for (int k = 0; k < IRU_ESKF_DIM; ++k) {
                sum += Phi[i][k] * ctx->P[k][j];
            }
            tmp[i][j] = sum;
        }
    }
    for (int i = 0; i < IRU_ESKF_DIM; ++i) {
        for (int j = i; j < IRU_ESKF_DIM; ++j) {
            double sum = 0.0;
            for (int k = 0; k < IRU_ESKF_DIM; ++k) {
                sum += tmp[i][k] * Phi[j][k];
            }
            ctx->P[i][j] = sum;
            ctx->P[j][i] = sum;
        }
    }

    double qa  = ctx->cfg.accel_noise_m_s2_sqrthz;
    double qg  = ctx->cfg.gyro_noise_rad_s_sqrthz;
    double qba = ctx->cfg.accel_bias_rw_m_s3_sqrthz;
    double qbg = ctx->cfg.gyro_bias_rw_rad_s2_sqrthz;

    double q_pos = (qa * qa) * (dt * dt * dt) / 3.0;
    double q_vel = (qa * qa) * dt;
    double q_att = (qg * qg) * dt;
    double q_ba  = (qba * qba) * dt;
    double q_bg  = (qbg * qbg) * dt;

    for (int i = 0; i < 3; ++i) {
        ctx->P[0 + i][0 + i]   += q_pos;
        ctx->P[3 + i][3 + i]   += q_vel;
        ctx->P[6 + i][6 + i]   += q_att;
        ctx->P[9 + i][9 + i]   += q_ba;
        ctx->P[12 + i][12 + i] += q_bg;
    }
}

int iru_eskf_row_update(IRU_Context *ctx,
                        const double h_row[IRU_ESKF_DIM],
                        double residual, double sigma,
                        double dx[IRU_ESKF_DIM]) {
    if (sigma <= 0.0 || !isfinite(residual) || !isfinite(sigma)) {
        return IRU_ERR_INVALID_DATA;
    }

    double Ph[IRU_ESKF_DIM];
    double hP_h = 0.0;
    double h_dx = 0.0;
    for (int i = 0; i < IRU_ESKF_DIM; ++i) {
        double sum = 0.0;
        for (int j = 0; j < IRU_ESKF_DIM; ++j) {
            sum += ctx->P[i][j] * h_row[j];
        }
        Ph[i] = sum;
        hP_h += h_row[i] * sum;
        h_dx += h_row[i] * dx[i];
    }

    double R = sigma * sigma;
    double S = hP_h + R;
    if (S <= 1.0e-18 || !isfinite(S)) return IRU_ERR_INVALID_DATA;

    double innov = residual - h_dx;
    if (ctx->cfg.innovation_gate_sigma > 0.0) {
        if (fabs(innov) > ctx->cfg.innovation_gate_sigma * sqrt(S)) {
            return IRU_ERR_OUTLIER_REJECTED;
        }
    }

    double K[IRU_ESKF_DIM];
    double inv_S = 1.0 / S;
    for (int i = 0; i < IRU_ESKF_DIM; ++i) {
        K[i] = Ph[i] * inv_S;
        dx[i] += K[i] * innov;
    }

    /* Joseph stabilized covariance update: P = (I - K*h^T)*P*(I - K*h^T)^T + K*R*K^T */
    double P_tmp[IRU_ESKF_DIM][IRU_ESKF_DIM];
    for (int i = 0; i < IRU_ESKF_DIM; ++i) {
        double ki = K[i];
        for (int j = 0; j < IRU_ESKF_DIM; ++j) {
            P_tmp[i][j] = ctx->P[i][j] - ki * Ph[j];
        }
    }
    double P_tmp_h[IRU_ESKF_DIM];
    for (int i = 0; i < IRU_ESKF_DIM; ++i) {
        double sum = 0.0;
        for (int j = 0; j < IRU_ESKF_DIM; ++j) {
            sum += P_tmp[i][j] * h_row[j];
        }
        P_tmp_h[i] = sum;
    }
    for (int i = 0; i < IRU_ESKF_DIM; ++i) {
        double ki = K[i];
        double pth_i = P_tmp_h[i];
        for (int j = i; j < IRU_ESKF_DIM; ++j) {
            double val = P_tmp[i][j] - pth_i * K[j] + ki * R * K[j];
            ctx->P[i][j] = val;
            ctx->P[j][i] = val;
        }
    }

    for (int i = 0; i < IRU_ESKF_DIM; ++i) {
        if (ctx->P[i][i] < 1.0e-18) ctx->P[i][i] = 1.0e-18;
    }
    return IRU_OK;
}

int iru_eskf_scalar_update(IRU_Context *ctx, int state_idx,
                           double residual, double sigma,
                           double dx[IRU_ESKF_DIM]) {
    if (sigma <= 0.0 || !isfinite(residual) || !isfinite(sigma)) {
        return IRU_ERR_INVALID_DATA;
    }

    double R = sigma * sigma;
    double S = ctx->P[state_idx][state_idx] + R;
    if (S <= 1.0e-18) return IRU_ERR_INVALID_DATA;

    double innov = residual - dx[state_idx];
    if (ctx->cfg.innovation_gate_sigma > 0.0) {
        if (fabs(innov) > ctx->cfg.innovation_gate_sigma * sqrt(S)) {
            return IRU_ERR_OUTLIER_REJECTED;
        }
    }

    double K[IRU_ESKF_DIM];
    double inv_S = 1.0 / S;
    for (int i = 0; i < IRU_ESKF_DIM; ++i) {
        K[i] = ctx->P[i][state_idx] * inv_S;
        dx[i] += K[i] * innov;
    }

    /* Joseph stabilized covariance update: P = (I - K*h^T)*P*(I - K*h^T)^T + K*R*K^T */
    double P_tmp[IRU_ESKF_DIM][IRU_ESKF_DIM];
    for (int i = 0; i < IRU_ESKF_DIM; ++i) {
        double ki = K[i];
        for (int j = 0; j < IRU_ESKF_DIM; ++j) {
            P_tmp[i][j] = ctx->P[i][j] - ki * ctx->P[state_idx][j];
        }
    }
    for (int i = 0; i < IRU_ESKF_DIM; ++i) {
        double ki = K[i];
        double p_i_idx = P_tmp[i][state_idx];
        for (int j = i; j < IRU_ESKF_DIM; ++j) {
            double val = P_tmp[i][j] - p_i_idx * K[j] + ki * R * K[j];
            ctx->P[i][j] = val;
            ctx->P[j][i] = val;
        }
    }

    for (int i = 0; i < IRU_ESKF_DIM; ++i) {
        if (ctx->P[i][i] < 1.0e-18) ctx->P[i][i] = 1.0e-18;
    }
    return IRU_OK;
}

void iru_eskf_inject_error(IRU_Context *ctx, const double dx[IRU_ESKF_DIM]) {
    /* Singularity-free Wander-Azimuth position injection into q_we */
    double C_we[3][3];
    geo_quat_to_dcm(ctx->q_we, C_we);
    double inv_rxx, inv_ryy, inv_rxy;
    iru_wander_inv_radii(C_we, ctx->lat_rad, ctx->alt_m,
                         &inv_rxx, &inv_ryy, &inv_rxy, nullptr, nullptr);

    double dtheta_we[3] = {
         inv_rxy * dx[0] + inv_ryy * dx[1],
        -inv_rxx * dx[0] - inv_rxy * dx[1],
         0.0
    };
    double dq_we[4], q_we_new[4];
    geo_quat_from_rotvec(dtheta_we, dq_we);
    geo_quat_mul(ctx->q_we, dq_we, q_we_new);
    geo_quat_normalize(q_we_new);
    memcpy(ctx->q_we, q_we_new, sizeof(ctx->q_we));

    ctx->alt_m -= dx[2];

    ctx->vel_w[0] += dx[3];
    ctx->vel_w[1] += dx[4];
    ctx->vel_w[2] += dx[5];

    /* Wander-frame attitude error left-multiplies q_bw */
    double dpsi[3] = {dx[6], dx[7], dx[8]};
    double dq[4], q_new[4];
    geo_quat_from_rotvec(dpsi, dq);
    geo_quat_mul(dq, ctx->q_bw, q_new);
    geo_quat_normalize(q_new);
    memcpy(ctx->q_bw, q_new, sizeof(ctx->q_bw));

    for (int i = 0; i < 3; ++i) {
        ctx->accel_bias[i] += dx[9 + i];
        ctx->gyro_bias[i]  += dx[12 + i];
    }

    /* Attitude reset Jacobian: G_psi = I - 0.5 * [dpsi]_x */
    double Gpsi[3][3] = {
        { 1.0,           0.5 * dpsi[2], -0.5 * dpsi[1]},
        {-0.5 * dpsi[2], 1.0,            0.5 * dpsi[0]},
        { 0.5 * dpsi[1],-0.5 * dpsi[0],  1.0          }
    };
    double rows[3][IRU_ESKF_DIM];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < IRU_ESKF_DIM; ++j) {
            rows[i][j] = Gpsi[i][0] * ctx->P[6][j] +
                         Gpsi[i][1] * ctx->P[7][j] +
                         Gpsi[i][2] * ctx->P[8][j];
        }
    }
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < IRU_ESKF_DIM; ++j) {
            ctx->P[6 + i][j] = rows[i][j];
        }
    }
    double cols[IRU_ESKF_DIM][3];
    for (int i = 0; i < IRU_ESKF_DIM; ++i) {
        for (int j = 0; j < 3; ++j) {
            cols[i][j] = ctx->P[i][6] * Gpsi[j][0] +
                         ctx->P[i][7] * Gpsi[j][1] +
                         ctx->P[i][8] * Gpsi[j][2];
        }
    }
    for (int i = 0; i < IRU_ESKF_DIM; ++i) {
        for (int j = 0; j < 3; ++j) {
            ctx->P[i][6 + j] = cols[i][j];
        }
    }
    for (int i = 0; i < IRU_ESKF_DIM; ++i) {
        for (int j = i + 1; j < IRU_ESKF_DIM; ++j) {
            double avg = 0.5 * (ctx->P[i][j] + ctx->P[j][i]);
            ctx->P[i][j] = avg;
            ctx->P[j][i] = avg;
        }
    }

    iru_sync_derived_state(ctx);
}
