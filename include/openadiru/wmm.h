//===-- openadiru/wmm.h - World Magnetic Model (WMM2025) --------*- C17 -*-===//
//
// Part of the OpenADIRU Project, under the GPLv3
// See https://www.gnu.org/licenses/gpl-3.0.en.html#license-text for license information.
//
//===----------------------------------------------------------------------===//

#ifndef OPENADIRU_WMM_H
#define OPENADIRU_WMM_H

#include "openadiru/export.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WMM_MAX_DEGREE 12

typedef enum BLACKOUT_ZONE {
    NORMAL = 0,
    CAUTION = 1,
    UNRELIABLE = 2
} BLACKOUT_ZONE;

typedef enum WMM_Error {
    WMM_OK = 0,
    WMM_ERR_NULL_ARG = -1,
    WMM_ERR_INVALID_DATA = -2,
    WMM_ERR_IO = -3,
    WMM_ERR_PARSE = -4
} WMM_Error;

typedef struct WMM_Model {
    double epoch;
    int    max_degree;
    double g[WMM_MAX_DEGREE + 1][WMM_MAX_DEGREE + 1];
    double h[WMM_MAX_DEGREE + 1][WMM_MAX_DEGREE + 1];
    double dg[WMM_MAX_DEGREE + 1][WMM_MAX_DEGREE + 1];
    double dh[WMM_MAX_DEGREE + 1][WMM_MAX_DEGREE + 1];
} WMM_Model;

typedef struct WMM_Result {
    double             x_nt;
    double             y_nt;
    double             z_nt;
    double             h_nt;
    double             f_nt;
    double             declination_deg;
    double             inclination_deg;
    enum BLACKOUT_ZONE boz;
} WMM_Result;

OPENADIRU_API void             wmm_init_2025(WMM_Model *model);
OPENADIRU_API const WMM_Model *wmm_default_model(void);
OPENADIRU_API int              wmm_load_cof_file(WMM_Model *model, const char *filepath);
OPENADIRU_API int              wmm_load_cof_string(WMM_Model *model, const char *cof_text);
OPENADIRU_API int              wmm_compute(const WMM_Model *model,
                                           double lat_deg,
                                           double lon_deg,
                                           double alt_m,
                                           double decimal_year,
                                           WMM_Result *out);

#ifdef __cplusplus
}
#endif

#endif /* OPENADIRU_WMM_H */
