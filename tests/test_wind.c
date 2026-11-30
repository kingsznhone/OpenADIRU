//===-- tests/test_wind.c - Wind triangle helper tests ----------*- C17 -*-===//

#include "openadiru/wind.h"
#include "test_common.h"

int main(void) {
    Wind_Result w;

    /* Flying North (0 deg T) at TAS 100 m/s, GS 80 m/s North -> 20 m/s headwind from 000 T */
    EXPECT_TRUE(wind_compute(80.0, 0.0, 100.0, 0.0, 116.0, 40.0, &w) == IRU_OK, "wind_compute ok");
    EXPECT_NEAR(w.wind_speed_mps, 20.0, 1e-6, "pure headwind speed");
    EXPECT_NEAR(test_angle_diff_deg(w.wind_dir_true_deg, 0.0), 0.0, 1e-6, "pure headwind dir true");
    EXPECT_NEAR(w.headwind_mps, 20.0, 1e-6, "headwind component");
    EXPECT_NEAR(w.crosswind_mps, 0.0, 1e-6, "crosswind component");

    /* Flying North (0 deg T) at TAS 100 m/s, pushed East: v_g = (100, +20) -> 20 m/s West wind (from 270 T) */
    double gs = hypot(100.0, 20.0);
    double trk = ToDegrees(atan2(20.0, 100.0));
    EXPECT_TRUE(wind_compute(gs, trk, 100.0, 0.0, 116.0, 40.0, &w) == IRU_OK, "crosswind ok");
    EXPECT_NEAR(w.wind_speed_mps, 20.0, 1e-6, "crosswind speed");
    EXPECT_NEAR(test_angle_diff_deg(w.wind_dir_true_deg, 270.0), 0.0, 1e-6, "West wind from 270T");
    EXPECT_NEAR(w.headwind_mps, 0.0, 1e-6, "zero headwind");
    EXPECT_NEAR(w.crosswind_mps, -20.0, 1e-6, "wind from left is negative");

    /* Convenience wrapper from IRU_Output */
    IRU_Output iru_snap = {0};
    iru_snap.ground_speed_mps = 120.0;
    iru_snap.track_true_deg = 90.0;
    iru_snap.heading_true_deg = 90.0;
    iru_snap.lat_deg = 40.0;
    iru_snap.lon_deg = 116.0;
    EXPECT_TRUE(wind_compute_from_iru(&iru_snap, 100.0, &w) == IRU_OK, "wind_compute_from_iru ok");
    EXPECT_NEAR(w.wind_speed_mps, 20.0, 1e-6, "pure tailwind speed");
    EXPECT_NEAR(w.headwind_mps, -20.0, 1e-6, "tailwind is negative headwind");
    EXPECT_NEAR(test_angle_diff_deg(w.wind_dir_true_deg, 270.0), 0.0, 1e-6, "tailwind from 270T");

    return test_finish("test_wind");
}
