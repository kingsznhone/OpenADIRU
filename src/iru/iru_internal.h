//===-- src/iru/iru_internal.h - Private IRU module declarations -*- C23 -*-===//
//
// Part of the OpenADIRU Project, under the GPLv3
// See https://www.gnu.org/licenses/gpl-3.0.en.html#license-text for license information.
//
//===----------------------------------------------------------------------===//

#ifndef OPENADIRU_IRU_INTERNAL_H
#define OPENADIRU_IRU_INTERNAL_H

#include "openadiru/iru.h"
#include "openadiru/converter.h"

#define IRU_DEG_TO_RAD   (OPENADIRU_PI / 180.0)
#define IRU_RAD_TO_DEG   (180.0 / OPENADIRU_PI)
#define IRU_MIN_COS_LAT  1.0e-12
#define IRU_MAX_IMU_DT_S 1.0

static inline double iru_clamp(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

/* Wander-azimuth frame & quaternion utilities (implemented in iru_mech.c) */
void iru_dcm_to_quat(const double C[3][3], double q[4]);
void iru_build_q_we(double lat_rad, double lon_rad, double wander_rad, double q_we[4]);
void iru_sync_derived_state(IRU_Context *ctx);
void iru_wander_inv_radii(const double C_we[3][3], double lat_rad, double alt_m,
                          double *inv_rxx, double *inv_ryy, double *inv_rxy,
                          double *rm_out, double *rn_out);
void iru_wander_earth_rate(const double C_we[3][3], double omega_ie_w[3]);
void iru_wander_transport_rate(const double C_we[3][3], double lat_rad, double alt_m,
                               const double vel_w[3], double omega_ew_w[3]);
void iru_horiz_residual_w(const double C_we[3][3], double ins_lat_rad, double ins_alt_m,
                          double ref_lat_rad, double ref_lon_rad,
                          double *rx_w, double *ry_w);

/* 15-state Wander-Azimuth ESKF internal routines (implemented in iru_eskf.c) */
void iru_eskf_propagate_covariance(IRU_Context *ctx,
                                   const double C_bw[3][3],
                                   const double f_w[3],
                                   const double omega_ie_w[3],
                                   const double omega_ew_w[3],
                                   double inv_rxx, double inv_ryy, double inv_rxy,
                                   double rm, double rn, double g,
                                   double dt);

int  iru_eskf_row_update(IRU_Context *ctx,
                         const double h_row[IRU_ESKF_DIM],
                         double residual, double sigma,
                         double dx[IRU_ESKF_DIM]);

int  iru_eskf_scalar_update(IRU_Context *ctx, int state_idx,
                            double residual, double sigma,
                            double dx[IRU_ESKF_DIM]);

void iru_eskf_inject_error(IRU_Context *ctx, const double dx[IRU_ESKF_DIM]);

#endif /* OPENADIRU_IRU_INTERNAL_H */
