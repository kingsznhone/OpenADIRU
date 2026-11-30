//===-- tests/test_wmm.c - Official NOAA WMM-2025 unit tests ----*- C23 -*-===//

#include "openadiru/iru.h"
#include "openadiru/wmm.h"
#include "test_common.h"
#include <stdio.h>

static void test_official_noaa_vectors(void) {
    /* Exact reference rows from NOAA NCEI WMM2025_TestValues.txt */
    struct {
        double year, alt_km, lat, lon;
        double dec, inc, H, X, Y, Z, F;
        enum BLACKOUT_ZONE boz;
    } refs[] = {
        {2025.0, 28.0,  89.0, -121.0, -99.77,  88.47,  1504.30,  -255.39, -1482.46,  56194.29, 56214.42, UNRELIABLE},
        {2025.0, 48.0,  80.0,  -96.0, -29.91,  87.77,  2164.29,  1875.98, -1079.27,  55623.04, 55665.13, CAUTION},
        {2025.0, 65.0,  43.0,   93.0,   0.50,  64.10, 24300.76, 24299.85,   210.52,  50037.92, 55626.62, NORMAL},
        {2025.0, 51.0, -33.0,  109.0,  -5.49, -67.50, 21838.05, 21737.78, -2090.27, -52710.00, 57054.75, NORMAL},
        {2025.0, 18.0,   0.0,   21.0,   1.29, -26.06, 29282.25, 29274.81,   659.80, -14316.72, 32594.76, NORMAL},
        {2025.5, 44.0,  33.0, -118.0,  11.10,  57.89, 23678.74, 23235.84,  4558.38,  37727.72, 44542.83, NORMAL},
        {2028.5, 65.0,  48.0,  148.0,  -9.55,  61.79, 23693.55, 23365.17, -3931.05,  44177.55, 50130.23, NORMAL},
        {2029.5, 18.0,   9.0, -172.0,   9.24,  15.85, 30922.51, 30521.00,  4966.94,   8779.47, 32144.69, NORMAL}
    };

    for (size_t i = 0; i < sizeof(refs) / sizeof(refs[0]); ++i) {
        WMM_Result r = {};
        EXPECT_TRUE(wmm_compute(nullptr, refs[i].lat, refs[i].lon, refs[i].alt_km * 1'000.0, refs[i].year, &r) == WMM_OK,
                    "wmm_compute ok");
        EXPECT_NEAR(r.declination_deg, refs[i].dec, 0.02, "WMM declination");
        EXPECT_NEAR(r.inclination_deg, refs[i].inc, 0.02, "WMM inclination");
        EXPECT_NEAR(r.h_nt, refs[i].H, 0.2, "WMM H");
        EXPECT_NEAR(r.x_nt, refs[i].X, 0.2, "WMM X");
        EXPECT_NEAR(r.y_nt, refs[i].Y, 0.2, "WMM Y");
        EXPECT_NEAR(r.z_nt, refs[i].Z, 0.2, "WMM Z");
        EXPECT_NEAR(r.f_nt, refs[i].F, 0.2, "WMM F");
        EXPECT_TRUE(r.boz == refs[i].boz, "WMM blackout zone");
    }
}

static void test_altitude_year_and_boundaries(void) {
    /* Aviation East-positive heading convention */
    double var_bj = iru_get_magnetic_offset(116.0, 40.0);
    EXPECT_TRUE(var_bj < -6.0 && var_bj > -9.0, "Beijing 2025 West declination");
    EXPECT_NEAR(test_angle_diff_deg(iru_get_true_heading(116.0, 40.0, 0.0), 360.0 + var_bj), 0.0, 1e-6, "Beijing 0M->True");
    EXPECT_NEAR(test_angle_diff_deg(iru_get_magnetic_heading(116.0, 40.0, 0.0), -var_bj), 0.0, 1e-6, "Beijing 0T->Mag");

    double var_la = iru_get_magnetic_offset(-118.0, 34.0);
    EXPECT_TRUE(var_la > 10.0 && var_la < 13.0, "LA 2025 East declination");
    EXPECT_NEAR(test_angle_diff_deg(iru_get_true_heading(-118.0, 34.0, 0.0), var_la), 0.0, 1e-6, "LA 0M->True");

    /* Field intensity decreases with altitude (inverse cube law) */
    WMM_Result r_sl = {}, r_100km = {};
    EXPECT_TRUE(wmm_compute(nullptr, 40.0, 116.0, 0.0, 2025.0, &r_sl) == WMM_OK, "sea level");
    EXPECT_TRUE(wmm_compute(nullptr, 40.0, 116.0, 100'000.0, 2025.0, &r_100km) == WMM_OK, "100 km alt");
    EXPECT_TRUE(r_100km.f_nt < r_sl.f_nt * 0.96, "field intensity decays with altitude");

    /* Secular variation changes declination from 2025 to 2029 */
    double d_2025 = iru_get_magnetic_offset_ex(-118.0, 34.0, 0.0, 2025.0);
    double d_2029 = iru_get_magnetic_offset_ex(-118.0, 34.0, 0.0, 2029.0);
    EXPECT_TRUE(fabs(d_2029 - d_2025) > 0.1, "secular variation updates declination over 4 years");

    /* Antimeridian continuity: +180 and -180 yield identical magnetic field */
    WMM_Result r_p180 = {}, r_m180 = {};
    EXPECT_TRUE(wmm_compute(nullptr, 35.0,  180.0, 10'000.0, 2026.0, &r_p180) == WMM_OK, "+180");
    EXPECT_TRUE(wmm_compute(nullptr, 35.0, -180.0, 10'000.0, 2026.0, &r_m180) == WMM_OK, "-180");
    EXPECT_NEAR(r_p180.declination_deg, r_m180.declination_deg, 1e-9, "antimeridian declination continuity");

    /* Exact geographic poles finite */
    double corners[4][2] = {{-180.0, -90.0}, {180.0, -90.0}, {-180.0, 90.0}, {180.0, 90.0}};
    for (int i = 0; i < 4; ++i) {
        WMM_Result r = {};
        EXPECT_TRUE(wmm_compute(nullptr, corners[i][1], corners[i][0], 0.0, 2025.0, &r) == WMM_OK, "pole eval ok");
        EXPECT_TRUE(isfinite(r.declination_deg) && isfinite(r.f_nt), "pole values finite");
    }
}

static void test_cof_loaders_and_errors(void) {
    WMM_Result out = {};
    EXPECT_TRUE(wmm_compute(nullptr, 0.0, 0.0, 0.0, 2025.0, nullptr) == WMM_ERR_NULL_ARG, "null out");
    EXPECT_TRUE(wmm_compute(nullptr, NAN, 0.0, 0.0, 2025.0, &out) == WMM_ERR_INVALID_DATA, "NaN lat");

    WMM_Model bad_model = {.epoch = 2025.0, .max_degree = 0};
    EXPECT_TRUE(wmm_compute(&bad_model, 0.0, 0.0, 0.0, 2025.0, &out) == WMM_ERR_INVALID_DATA, "zero degree model");

    const char *mini_cof =
        "    2025.0            WMM-TEST     01/01/2025\n"
        "  1  0  -29351.8       0.0       12.0        0.0\n"
        "  1  1   -1410.8    4545.4        9.7      -21.5\n"
        "999999999999999999999999999999999999999999999999\n";
    WMM_Model parsed = {};
    EXPECT_TRUE(wmm_load_cof_string(&parsed, mini_cof) == WMM_OK, "wmm_load_cof_string ok");
    EXPECT_TRUE(parsed.max_degree == 1, "parsed max_degree == 1");
    EXPECT_NEAR(parsed.g[1][0], -29351.8, 1e-9, "parsed g[1][0]");
    EXPECT_NEAR(parsed.dh[1][1], -21.5, 1e-9, "parsed dh[1][1]");

    /* Malformed string & missing file errors */
    EXPECT_TRUE(wmm_load_cof_string(&parsed, "garbage without coeffs\n") == WMM_ERR_PARSE, "corrupt cof string");
    EXPECT_TRUE(wmm_load_cof_file(&parsed, "nonexistent_wmm_file.cof") == WMM_ERR_IO, "missing cof file");

    /* Real file roundtrip */
    const char *tmp_path = "test_tmp_wmm.cof";
    FILE *fp = fopen(tmp_path, "wb");
    EXPECT_TRUE(fp != nullptr, "create temp cof file");
    if (fp != nullptr) {
        fputs(mini_cof, fp);
        fclose(fp);
        WMM_Model from_file = {};
        EXPECT_TRUE(wmm_load_cof_file(&from_file, tmp_path) == WMM_OK, "wmm_load_cof_file ok");
        EXPECT_NEAR(from_file.h[1][1], 4545.4, 1e-9, "file-loaded h[1][1]");
        remove(tmp_path);
    }
}

int main(void) {
    test_official_noaa_vectors();
    test_altitude_year_and_boundaries();
    test_cof_loaders_and_errors();
    return test_finish("test_wmm");
}
