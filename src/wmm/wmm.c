//===-- src/wmm/wmm.c - World Magnetic Model spherical harmonics -*- C17 -*-===//
//
// Part of the OpenADIRU Project, under the GPLv3
// See https://www.gnu.org/licenses/gpl-3.0.en.html#license-text for license information.
//
//===----------------------------------------------------------------------===//

#include "openadiru/wmm.h"
#include "openadiru/converter.h"
#include "openadiru/geo.h"
#include "wmm2025_data.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static const double WMM_WGS84_E2   = OPENADIRU_WGS84_F * (2.0 - OPENADIRU_WGS84_F);
static const double WMM_RE_M       = 6371200.0;
static const double WMM_DEG_TO_RAD = OPENADIRU_PI / 180.0;
static const double WMM_RAD_TO_DEG = 180.0 / OPENADIRU_PI;

void wmm_init_2025(WMM_Model *model) {
    if (!model) return;
    memset(model, 0, sizeof(*model));
    model->epoch = 2025.0;
    model->max_degree = WMM_MAX_DEGREE;

    size_t count = sizeof(WMM2025_COEFFS) / sizeof(WMM2025_COEFFS[0]);
    for (size_t i = 0; i < count; ++i) {
        int n = WMM2025_COEFFS[i].n;
        int m = WMM2025_COEFFS[i].m;
        model->g[n][m]  = WMM2025_COEFFS[i].g;
        model->h[n][m]  = WMM2025_COEFFS[i].h;
        model->dg[n][m] = WMM2025_COEFFS[i].dg;
        model->dh[n][m] = WMM2025_COEFFS[i].dh;
    }
}

const WMM_Model *wmm_default_model(void) {
    static WMM_Model s_wmm2025;
    static int s_initialized = 0;
    if (!s_initialized) {
        wmm_init_2025(&s_wmm2025);
        s_initialized = 1;
    }
    return &s_wmm2025;
}

int wmm_load_cof_string(WMM_Model *model, const char *cof_text) {
    if (!model || !cof_text) return WMM_ERR_NULL_ARG;

    WMM_Model parsed;
    memset(&parsed, 0, sizeof(parsed));

    const char *p = cof_text;
    char line[256];
    int got_header = 0;
    int max_n = 0;

    while (*p != '\0') {
        size_t len = 0;
        while (*p != '\0' && *p != '\n' && *p != '\r') {
            if (len + 1 < sizeof(line)) line[len++] = *p;
            p++;
        }
        line[len] = '\0';
        while (*p == '\r' || *p == '\n') p++;

        if (len == 0) continue;
        if (strncmp(line, "999999", 6) == 0) break;

        if (!got_header) {
            double epoch = 0.0;
            if (sscanf(line, "%lf", &epoch) == 1) {
                parsed.epoch = epoch;
                got_header = 1;
            }
            continue;
        }

        int n = 0, m = 0;
        double g = 0.0, h = 0.0, dg = 0.0, dh = 0.0;
        if (sscanf(line, "%d %d %lf %lf %lf %lf", &n, &m, &g, &h, &dg, &dh) == 6) {
            if (n >= 1 && n <= WMM_MAX_DEGREE && m >= 0 && m <= n) {
                parsed.g[n][m]  = g;
                parsed.h[n][m]  = h;
                parsed.dg[n][m] = dg;
                parsed.dh[n][m] = dh;
                if (n > max_n) max_n = n;
            }
        }
    }

    if (!got_header || max_n == 0) return WMM_ERR_PARSE;
    parsed.max_degree = max_n;
    *model = parsed;
    return WMM_OK;
}

int wmm_load_cof_file(WMM_Model *model, const char *filepath) {
    if (!model || !filepath) return WMM_ERR_NULL_ARG;

    FILE *fp = fopen(filepath, "rb");
    if (!fp) return WMM_ERR_IO;

    char buf[16384];
    size_t nread = fread(buf, 1, sizeof(buf) - 1, fp);
    fclose(fp);
    if (nread == 0) return WMM_ERR_IO;
    buf[nread] = '\0';

    return wmm_load_cof_string(model, buf);
}

int wmm_compute(const WMM_Model *model,
                double lat_deg,
                double lon_deg,
                double alt_m,
                double decimal_year,
                WMM_Result *out) {
    if (!out) return WMM_ERR_NULL_ARG;
    if (!isfinite(lat_deg) || !isfinite(lon_deg) || !isfinite(alt_m) || !isfinite(decimal_year)) {
        return WMM_ERR_INVALID_DATA;
    }

    const WMM_Model *m = model ? model : wmm_default_model();
    int N = m->max_degree;
    if (N < 1 || N > WMM_MAX_DEGREE) return WMM_ERR_INVALID_DATA;

    if (lat_deg > 90.0)  lat_deg = 90.0;
    if (lat_deg < -90.0) lat_deg = -90.0;

    double phi = lat_deg * WMM_DEG_TO_RAD;
    double lam = lon_deg * WMM_DEG_TO_RAD;
    double sin_phi = sin(phi);
    double cos_phi = cos(phi);

    /* Geodetic -> geocentric spherical */
    double rc = OPENADIRU_WGS84_A / sqrt(1.0 - WMM_WGS84_E2 * sin_phi * sin_phi);
    double p_cyl = (rc + alt_m) * cos_phi;
    double z_cyl = (rc * (1.0 - WMM_WGS84_E2) + alt_m) * sin_phi;
    double r = sqrt(p_cyl * p_cyl + z_cyl * z_cyl);

    double sin_phig = z_cyl / r;
    double cos_phig = p_cyl / r;
    double phi_gc = atan2(z_cyl, p_cyl);

    /* Schmidt semi-normalized associated Legendre functions & derivatives */
    double P[WMM_MAX_DEGREE + 1][WMM_MAX_DEGREE + 1];
    double dP[WMM_MAX_DEGREE + 1][WMM_MAX_DEGREE + 1];
    memset(P, 0, sizeof(P));
    memset(dP, 0, sizeof(dP));

    P[0][0]  = 1.0;
    P[1][0]  = sin_phig;
    dP[1][0] = cos_phig;
    P[1][1]  = cos_phig;
    dP[1][1] = -sin_phig;

    for (int n = 2; n <= N; ++n) {
        double k_diag = sqrt((double)(2 * n - 1) / (double)(2 * n));
        P[n][n]  = k_diag * cos_phig * P[n - 1][n - 1];
        dP[n][n] = k_diag * (cos_phig * dP[n - 1][n - 1] - sin_phig * P[n - 1][n - 1]);

        double k_sub = sqrt((double)(2 * n - 1));
        P[n][n - 1]  = k_sub * sin_phig * P[n - 1][n - 1];
        dP[n][n - 1] = k_sub * (sin_phig * dP[n - 1][n - 1] + cos_phig * P[n - 1][n - 1]);

        for (int mm = 0; mm <= n - 2; ++mm) {
            double denom  = sqrt((double)(n * n - mm * mm));
            double k_prev = sqrt((double)((n - 1) * (n - 1) - mm * mm));
            double a_term = (double)(2 * n - 1);

            P[n][mm]  = (a_term * sin_phig * P[n - 1][mm] - k_prev * P[n - 2][mm]) / denom;
            dP[n][mm] = (a_term * (sin_phig * dP[n - 1][mm] + cos_phig * P[n - 1][mm]) -
                         k_prev * dP[n - 2][mm]) / denom;
        }
    }

    double cos_mlam[WMM_MAX_DEGREE + 1];
    double sin_mlam[WMM_MAX_DEGREE + 1];
    cos_mlam[0] = 1.0;
    sin_mlam[0] = 0.0;
    cos_mlam[1] = cos(lam);
    sin_mlam[1] = sin(lam);
    for (int mm = 2; mm <= N; ++mm) {
        cos_mlam[mm] = cos_mlam[mm - 1] * cos_mlam[1] - sin_mlam[mm - 1] * sin_mlam[1];
        sin_mlam[mm] = sin_mlam[mm - 1] * cos_mlam[1] + cos_mlam[mm - 1] * sin_mlam[1];
    }

    double dt_yr = decimal_year - m->epoch;
    double ratio = WMM_RE_M / r;
    double ratio_pow = ratio * ratio;

    double x_gc = 0.0, y_gc = 0.0, z_gc = 0.0;
    int near_pole = (fabs(cos_phig) < 1.0e-10);

    for (int n = 1; n <= N; ++n) {
        ratio_pow *= ratio;
        for (int mm = 0; mm <= n; ++mm) {
            double g_t = m->g[n][mm] + dt_yr * m->dg[n][mm];
            double h_t = m->h[n][mm] + dt_yr * m->dh[n][mm];

            double gh_cos = g_t * cos_mlam[mm] + h_t * sin_mlam[mm];
            double gh_sin = g_t * sin_mlam[mm] - h_t * cos_mlam[mm];

            x_gc -= ratio_pow * gh_cos * dP[n][mm];
            z_gc -= (double)(n + 1) * ratio_pow * gh_cos * P[n][mm];

            if (mm > 0) {
                if (!near_pole) {
                    y_gc += ratio_pow * (double)mm * gh_sin * (P[n][mm] / cos_phig);
                } else if (mm == 1) {
                    double p_over_c = (sin_phig >= 0.0) ? -dP[n][1] : dP[n][1];
                    y_gc += ratio_pow * gh_sin * p_over_c;
                }
            }
        }
    }

    /* Geocentric -> geodetic NED */
    double delta_phi = phi - phi_gc;
    double cos_d = cos(delta_phi);
    double sin_d = sin(delta_phi);

    double x =  x_gc * cos_d + z_gc * sin_d;
    double y =  y_gc;
    double z = -x_gc * sin_d + z_gc * cos_d;
    double h = hypot(x, y);

    out->x_nt = x;
    out->y_nt = y;
    out->z_nt = z;
    out->h_nt = h;
    out->f_nt = hypot(h, z);
    out->declination_deg = atan2(y, x) * WMM_RAD_TO_DEG;
    out->inclination_deg = atan2(z, h) * WMM_RAD_TO_DEG;

    if (h < 2000.0) {
        out->boz = UNRELIABLE;
    } else if (h < 6000.0) {
        out->boz = CAUTION;
    } else {
        out->boz = NORMAL;
    }
    return WMM_OK;
}
