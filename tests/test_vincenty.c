//===-- tests/test_vincenty.c - Converter & Vincenty unit tests -*- C23 -*-===//

#include "openadiru/converter.h"
#include "openadiru/vincenty.h"
#include "test_common.h"

int main(void) {
    /* Full converter coverage */
    EXPECT_NEAR(knots_to_mps(mps_to_knots(100.0)), 100.0, 1e-6, "mps<->knots roundtrip");
    EXPECT_NEAR(kph_to_knots(knots_to_kph(250.0)), 250.0, 1e-2, "kph<->knots roundtrip");
    EXPECT_NEAR(feet_to_meter(meter_to_feet(1'000.0)), 1'000.0, 1e-3, "meter<->feet roundtrip");
    EXPECT_NEAR(inHg_to_hPa(29.92, 15.0), 1'010.5, 5.0, "inHg->hPa standard");
    EXPECT_NEAR(hPa_to_inHg(inHg_to_hPa(29.92, 15.0), 15.0), 29.92, 1e-6, "inHg<->hPa roundtrip");
    EXPECT_NEAR(ToDegrees(ToRadians(180.0)), 180.0, 1e-12, "deg<->rad roundtrip");

    /* Vincenty WGS-84 inverse & direct roundtrip */
    double dist = VincentyInvDistance(43.76667, 87.68333, 30.66667, 104.06667);
    double fwd  = VincentyInvFwdAzimuth(43.76667, 87.68333, 30.66667, 104.06667);
    double rev  = VincentyInvRevAzimuth(43.76667, 87.68333, 30.66667, 104.06667, true);
    EXPECT_NEAR(dist, 2'048'847.88, 1.0, "Urumqi-Chengdu WGS-84 geodesic distance");
    EXPECT_TRUE(fwd > 0.0 && fwd < 360.0 && rev > 0.0 && rev < 360.0, "azimuths in (0,360)");

    double lat2 = VincentyDirLat(43.76667, 87.68333, fwd, dist);
    double lon2 = VincentyDirLon(43.76667, 87.68333, fwd, dist);
    double rev2 = VincentyDirRevAzimuth(43.76667, 87.68333, fwd, dist, true);
    EXPECT_NEAR(lat2, 30.66667, 1e-6, "Vincenty Dir/Inv lat roundtrip");
    EXPECT_NEAR(lon2, 104.06667, 1e-6, "Vincenty Dir/Inv lon roundtrip");
    EXPECT_NEAR(test_angle_diff_deg(rev2, rev), 0.0, 1e-4, "Vincenty Dir/Inv rev azimuth");

    /* Coincident points return zero distance */
    EXPECT_NEAR(VincentyInvDistance(40.0, 116.0, 40.0, 116.0), 0.0, 1e-9, "coincident zero distance");

    /* Normalization helpers */
    EXPECT_NEAR(normalize_longitude(181.0), -179.0, 1e-9, "normalize_longitude +181 -> -179");
    EXPECT_NEAR(normalize_azimuth(-30.0, true), 330.0, 1e-9, "normalize_azimuth -30 -> 330");
    EXPECT_TRUE(get_sign(-5.0) == -1 && get_sign(5.0) == 1, "get_sign");

    return test_finish("test_vincenty");
}
