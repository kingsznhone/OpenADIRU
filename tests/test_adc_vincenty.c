//===-- tests/test_adc_vincenty.c - ADC, Converter & Vincenty ---*- C17 -*-===//

#include "openadiru/adc.h"
#include "openadiru/converter.h"
#include "openadiru/vincenty.h"
#include "test_common.h"

int main(void) {
    double pa = get_pressure_altitude(70121.0, 101325.0);
    EXPECT_NEAR(pa, 3000.0, 20.0, "pressure_altitude at 70121 Pa");

    double mach = get_mach_number(30000.0, 44500.0);
    EXPECT_TRUE(mach > 0.7 && mach < 0.9, "subsonic Mach range");
    double tas = get_true_airspeed(mach, 245.15);
    EXPECT_TRUE(tas > 200.0 && tas < 300.0, "TAS range");
    EXPECT_NEAR(knots_to_mps(mps_to_knots(100.0)), 100.0, 1e-6, "mps<->knots roundtrip");
    EXPECT_NEAR(feet_to_meter(meter_to_feet(1000.0)), 1000.0, 1e-3, "meter<->feet roundtrip");

    double dist = VincentyInvDistance(43.76667, 87.68333, 30.66667, 104.06667);
    double fwd  = VincentyInvFwdAzimuth(43.76667, 87.68333, 30.66667, 104.06667);
    EXPECT_NEAR(dist, 2048847.88, 1.0, "Urumqi-Chengdu WGS-84 geodesic distance");
    double lat2 = VincentyDirLat(43.76667, 87.68333, fwd, dist);
    double lon2 = VincentyDirLon(43.76667, 87.68333, fwd, dist);
    EXPECT_NEAR(lat2, 30.66667, 1e-6, "Vincenty Dir/Inv lat roundtrip");
    EXPECT_NEAR(lon2, 104.06667, 1e-6, "Vincenty Dir/Inv lon roundtrip");

    return test_finish("test_adc_vincenty");
}
