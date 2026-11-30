//===-- src/iru/iru_internal.h - Private IRU module declarations -*- C17 -*-===//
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
#define IRU_MIN_COS_LAT  1.0e-6
#define IRU_MAX_IMU_DT_S 1.0

static inline double iru_clamp(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

/* 15-state ESKF internal routines (implemented in iru_eskf.c) */
void iru_eskf_propagate_covariance(IRU_Context *ctx,
                                   const double C_bn[3][3],
                                   const double f_n[3],
                                   const double omega_ie_n[3],
                                   const double omega_en_n[3],
                                   double rm, double rn, double g,
                                   double dt);

int  iru_eskf_scalar_update(IRU_Context *ctx, int state_idx,
                            double residual, double sigma,
                            double dx[IRU_ESKF_DIM]);

void iru_eskf_inject_error(IRU_Context *ctx, const double dx[IRU_ESKF_DIM]);

#endif /* OPENADIRU_IRU_INTERNAL_H */
