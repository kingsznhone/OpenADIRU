//===-- tests/test_wind.c - Wind triangle unit tests ------------*- C23 -*-===//

#include "openadiru/wind.h"
#include "test_common.h"

int main(void) {
    Wind_Result w = {};

    /* Defensive error checks */
    EXPECT_TRUE(wind_compute(100.0, 0.0, 100.0, 0.0, 116.0, 40.0, nullptr) == IRU_ERR_NULL_ARG, "null out");
    EXPECT_TRUE(wind_compute(NAN, 0.0, 100.0, 0.0, 116.0, 40.0, &w) == IRU_ERR_INVALID_DATA, "NaN GS");

    /* Zero wind produces clean zeros without NaN */
    EXPECT_TRUE(wind_compute(100.0, 45.0, 100.0, 45.0, 116.0, 40.0, &w) == IRU_OK, "zero wind ok");
    EXPECT_NEAR(w.wind_speed_mps, 0.0, 1e-9, "zero wind speed");
    EXPECT_TRUE(isfinite(w.wind_dir_true_deg) && isfinite(w.headwind_mps), "zero wind finite");

    /* Pure headwind: Flying North (000T) at TAS 100, GS 80 North -> 20 m/s from 000T */
    EXPECT_TRUE(wind_compute(80.0, 0.0, 100.0, 0.0, 116.0, 40.0, &w) == IRU_OK, "headwind ok");
    EXPECT_NEAR(w.wind_speed_mps, 20.0, 1e-6, "pure headwind speed");
    EXPECT_NEAR(test_angle_diff_deg(w.wind_dir_true_deg, 0.0), 0.0, 1e-6, "pure headwind dir");
    EXPECT_NEAR(w.headwind_mps, 20.0, 1e-6, "headwind component");
    EXPECT_NEAR(w.crosswind_mps, 0.0, 1e-6, "crosswind component");

    /* Crosswind from LEFT (West wind 270T pushes aircraft East while heading North) */
    double gs = hypot(100.0, 20.0);
    double trk = ToDegrees(atan2(20.0, 100.0));
    EXPECT_TRUE(wind_compute(gs, trk, 100.0, 0.0, 116.0, 40.0, &w) == IRU_OK, "left crosswind ok");
    EXPECT_NEAR(w.wind_speed_mps, 20.0, 1e-6, "left crosswind speed");
    EXPECT_NEAR(test_angle_diff_deg(w.wind_dir_true_deg, 270.0), 0.0, 1e-6, "West wind 270T");
    EXPECT_NEAR(w.crosswind_mps, -20.0, 1e-6, "wind from left is negative");

    /* Crosswind from RIGHT (East wind 090T pushes aircraft West while heading North) */
    double trk_w = ToDegrees(atan2(-20.0, 100.0));
    EXPECT_TRUE(wind_compute(gs, trk_w, 100.0, 0.0, 116.0, 40.0, &w) == IRU_OK, "right crosswind ok");
    EXPECT_NEAR(test_angle_diff_deg(w.wind_dir_true_deg, 90.0), 0.0, 1e-6, "East wind 090T");
    EXPECT_NEAR(w.crosswind_mps, 20.0, 1e-6, "wind from right is positive");

    /* Pure tailwind via IRU + ADC combined helper */
    IRU_Output iru_snap = {
        .lat_deg = 40.0, .lon_deg = 116.0,
        .heading_true_deg = 90.0, .ground_speed_mps = 120.0, .track_true_deg = 90.0
    };
    ADC_Output adc_snap = {.valid_outputs = ADC_OUT_ALTITUDE | ADC_OUT_AIRSPEED | ADC_OUT_TEMP_TAS, .tas_mps = 100.0};
    EXPECT_TRUE(wind_compute_from_adiru(&iru_snap, &adc_snap, &w) == IRU_OK, "wind_compute_from_adiru ok");
    EXPECT_NEAR(w.wind_speed_mps, 20.0, 1e-6, "tailwind speed");
    EXPECT_NEAR(w.headwind_mps, -20.0, 1e-6, "tailwind is negative headwind");
    EXPECT_NEAR(test_angle_diff_deg(w.wind_dir_true_deg, 270.0), 0.0, 1e-6, "tailwind from 270T");

    /* ADC missing TAS must be rejected cleanly */
    ADC_Output adc_no_tas = {.valid_outputs = ADC_OUT_ALTITUDE, .tas_mps = 0.0};
    EXPECT_TRUE(wind_compute_from_adiru(&iru_snap, &adc_no_tas, &w) == IRU_ERR_INVALID_DATA, "missing TAS rejected");

    return test_finish("test_wind");
}
