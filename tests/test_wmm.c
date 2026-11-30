//===-- tests/test_wmm.c - Official NOAA WMM-2025 verification --*- C17 -*-===//

#include "openadiru/iru.h"
#include "openadiru/wmm.h"
#include "test_common.h"

int main(void) {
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
        WMM_Result r;
        EXPECT_TRUE(wmm_compute(NULL, refs[i].lat, refs[i].lon, refs[i].alt_km * 1000.0, refs[i].year, &r) == WMM_OK,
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

    double var_bj = iru_get_magnetic_offset(116.0, 40.0);
    EXPECT_TRUE(var_bj < -6.0 && var_bj > -9.0, "Beijing 2025 West declination");
    EXPECT_NEAR(test_angle_diff_deg(iru_get_true_heading(116.0, 40.0, 0.0), 360.0 + var_bj), 0.0, 1e-6, "Beijing 0M->True");
    EXPECT_NEAR(test_angle_diff_deg(iru_get_magnetic_heading(116.0, 40.0, 0.0), -var_bj), 0.0, 1e-6, "Beijing 0T->Mag");

    double var_la = iru_get_magnetic_offset(-118.0, 34.0);
    EXPECT_TRUE(var_la > 10.0 && var_la < 13.0, "LA 2025 East declination");
    EXPECT_NEAR(test_angle_diff_deg(iru_get_true_heading(-118.0, 34.0, 0.0), var_la), 0.0, 1e-6, "LA 0M->True");
    EXPECT_NEAR(test_angle_diff_deg(iru_get_magnetic_heading(-118.0, 34.0, 0.0), 360.0 - var_la), 0.0, 1e-6, "LA 0T->Mag");

    double corners[4][2] = {{-180.0, -90.0}, {180.0, -90.0}, {-180.0, 90.0}, {180.0, 90.0}};
    for (int i = 0; i < 4; ++i) {
        WMM_Result r;
        EXPECT_TRUE(wmm_compute(NULL, corners[i][1], corners[i][0], 0.0, 2025.0, &r) == WMM_OK, "pole eval ok");
        EXPECT_TRUE(isfinite(r.declination_deg) && isfinite(r.f_nt), "pole values finite");
    }

    const char *mini_cof =
        "    2025.0            WMM-TEST     01/01/2025\n"
        "  1  0  -29351.8       0.0       12.0        0.0\n"
        "  1  1   -1410.8    4545.4        9.7      -21.5\n"
        "999999999999999999999999999999999999999999999999\n";
    WMM_Model parsed;
    EXPECT_TRUE(wmm_load_cof_string(&parsed, mini_cof) == WMM_OK, "wmm_load_cof_string ok");
    EXPECT_TRUE(parsed.max_degree == 1, "parsed max_degree == 1");
    EXPECT_NEAR(parsed.g[1][0], -29351.8, 1e-9, "parsed g[1][0]");
    EXPECT_NEAR(parsed.dh[1][1], -21.5, 1e-9, "parsed dh[1][1]");

    return test_finish("test_wmm");
}
