//===-- tests/test_adc.c - Comprehensive ADC & ADR unit tests ---*- C23 -*-===//

#include "openadiru/adc.h"
#include "test_common.h"

static void test_stateless_formulas(void) {
    /* Standard altitude at ~3000 m */
    double pa = get_pressure_altitude(70'121.0, STANDARD_PRESSURE_PA);
    EXPECT_NEAR(pa, 3'000.0, 20.0, "pressure altitude at 70121 Pa");

    /* Below sea level (Dead Sea / high pressure > 101325 Pa) */
    double pa_below_sl = get_pressure_altitude(105'000.0, STANDARD_PRESSURE_PA);
    EXPECT_TRUE(pa_below_sl < -250.0 && pa_below_sl > -400.0, "below sea-level negative altitude");

    /* Exact C0 continuity across 11,000 m tropopause */
    double alt_below = get_pressure_altitude(22'635.0, STANDARD_PRESSURE_PA);
    double alt_above = get_pressure_altitude(22'633.0, STANDARD_PRESSURE_PA);
    EXPECT_TRUE(fabs(alt_above - alt_below) < 2.0, "tropopause continuity");

    /* Stratosphere (~15,000 m, ISA pressure ~12,045 Pa) */
    double pa_strat = get_pressure_altitude(12'045.0, STANDARD_PRESSURE_PA);
    EXPECT_NEAR(pa_strat, 15'000.0, 100.0, "stratosphere altitude at 12045 Pa");

    /* Subsonic Mach, EAS & TAS with configurable recovery factor */
    double mach = get_mach_number(30'000.0, 44'500.0);
    EXPECT_TRUE(mach > 0.7 && mach < 0.9, "subsonic Mach range");
    double eas = get_equivalent_airspeed(mach, 30'000.0);
    EXPECT_TRUE(eas > 120.0 && eas < 180.0, "subsonic EAS range");

    double sat_r100 = get_static_temperature_ex(mach, 245.15, 1.0);
    double sat_r085 = get_static_temperature_ex(mach, 245.15, 0.85);
    EXPECT_TRUE(sat_r085 > sat_r100, "lower recovery factor yields higher SAT");
    double tas_r100 = get_true_airspeed_ex(mach, 245.15, 1.0);
    double tas_r085 = get_true_airspeed_ex(mach, 245.15, 0.85);
    EXPECT_TRUE(tas_r085 > tas_r100, "lower recovery factor yields higher TAS");

    /* Supersonic high-altitude CAS (Pt < P0, Mach ~1.6) */
    double ps_high = 12'000.0;
    double pt_supersonic = ps_high * 3.805;
    double mach_sup = get_mach_number(ps_high, pt_supersonic);
    double cas_sup  = get_calibrated_airspeed(ps_high, pt_supersonic);
    EXPECT_TRUE(mach_sup > 1.4 && mach_sup < 1.8, "supersonic Mach");
    EXPECT_TRUE(cas_sup > 180.0 && cas_sup < 280.0, "supersonic high-alt CAS realistic");

    /* Zero / negative pressure & temperature guards */
    EXPECT_NEAR(get_pressure_altitude(-10.0, STANDARD_PRESSURE_PA), 0.0, 1e-12, "neg pressure alt guard");
    EXPECT_NEAR(get_sonic_speed(-5.0), 0.0, 1e-12, "neg SAT sonic speed guard");
    EXPECT_NEAR(get_mach_number(100'000.0, 99'000.0), 0.0, 1e-12, "Pt < Ps returns 0 Mach");
    EXPECT_NEAR(get_calibrated_airspeed(100'000.0, 99'000.0), 0.0, 1e-12, "Pt < Ps returns 0 CAS");
    EXPECT_NEAR(get_equivalent_airspeed(-0.5, 50'000.0), 0.0, 1e-12, "neg Mach EAS guard");
}

static void test_defensive_errors(void) {
    ADC_Context ctx = {};
    ADC_Output out = {};
    ADC_ProbeSample sample = {
        .timestamp_us = 100'000ULL,
        .valid_flags = ADC_HAS_STATIC_P,
        .static_pressure_pa = 100'000.0
    };

    /* Null & uninitialized guards */
    EXPECT_TRUE(adc_init(nullptr, nullptr) == ADC_ERR_NULL_ARG, "init null ctx");
    EXPECT_TRUE(adc_feed_probe(nullptr, &sample) == ADC_ERR_NULL_ARG, "feed null ctx");
    EXPECT_TRUE(adc_feed_probe(&ctx, nullptr) == ADC_ERR_NULL_ARG, "feed null sample");
    EXPECT_TRUE(adc_feed_probe(&ctx, &sample) == ADC_ERR_NOT_INITIALIZED, "feed before init");
    EXPECT_TRUE(adc_get_output(&ctx, &out) == ADC_ERR_NOT_INITIALIZED, "output before init");
    EXPECT_TRUE(adc_set_qnh(&ctx, STANDARD_PRESSURE_PA) == ADC_ERR_NOT_INITIALIZED, "qnh before init");

    EXPECT_TRUE(adc_init(&ctx, nullptr) == ADC_OK, "default init ok");

    /* Invalid QNH bounds & STD helper */
    EXPECT_TRUE(adc_set_qnh(&ctx, 50'000.0) == ADC_ERR_INVALID_DATA, "QNH too low");
    EXPECT_TRUE(adc_set_qnh(&ctx, 130'000.0) == ADC_ERR_INVALID_DATA, "QNH too high");
    EXPECT_TRUE(adc_set_qnh(&ctx, NAN) == ADC_ERR_INVALID_DATA, "QNH NaN");
    EXPECT_TRUE(adc_set_qnh_std(&ctx) == ADC_OK, "set QNH STD ok");

    /* Invalid probe payloads */
    ADC_ProbeSample empty = {.timestamp_us = 100'000ULL, .valid_flags = 0};
    EXPECT_TRUE(adc_feed_probe(&ctx, &empty) == ADC_ERR_INVALID_DATA, "empty flags");

    ADC_ProbeSample bad_ps = {.timestamp_us = 100'000ULL, .valid_flags = ADC_HAS_STATIC_P, .static_pressure_pa = NAN};
    EXPECT_TRUE(adc_feed_probe(&ctx, &bad_ps) == ADC_ERR_INVALID_DATA, "NaN static pressure");

    ADC_ProbeSample bad_tat = {.timestamp_us = 100'000ULL, .valid_flags = ADC_HAS_TAT, .tat_k = 50.0};
    EXPECT_TRUE(adc_feed_probe(&ctx, &bad_tat) == ADC_ERR_INVALID_DATA, "out-of-range TAT");

    /* Backward timestamp rejected */
    EXPECT_TRUE(adc_feed_probe(&ctx, &sample) == ADC_OK, "valid baseline probe");
    ADC_ProbeSample backwards = {.timestamp_us = 50'000ULL, .valid_flags = ADC_HAS_STATIC_P, .static_pressure_pa = 99'000.0};
    EXPECT_TRUE(adc_feed_probe(&ctx, &backwards) == ADC_ERR_INVALID_DT, "backward timestamp");
}

static void test_stateful_climb_descent_lpf_and_qnh(void) {
    ADC_Config cfg = {};
    adc_config_default(&cfg);
    cfg.pressure_lpf_tau_s = 0.0;
    cfg.vsi_lpf_tau_s = 0.2;
    cfg.cas_rate_lpf_tau_s = 0.2;

    ADC_Context ctx = {};
    EXPECT_TRUE(adc_init(&ctx, &cfg) == ADC_OK, "adc_init ok");

    constexpr double dt = 0.05;
    constexpr double exponent =
        (UNIVERSAL_GAS_CONSTANT * 0.0065) / (STANDARD_GRAVITY * MOLAR_MASS_OF_AIR);

    /* Phase 1: Steady climb +10 m/s, accelerating CAS */
    for (int k = 0; k <= 100; ++k) {
        double t = k * dt;
        double alt = 1'000.0 + 10.0 * t;
        double ps = STANDARD_PRESSURE_PA * pow(1.0 - 0.0065 * alt / 288.15, 1.0 / exponent);
        double qc = 6'000.0 + 300.0 * t;
        uint32_t flags = ADC_HAS_STATIC_P | ADC_HAS_TOTAL_P | ((k % 4 == 0) ? ADC_HAS_TAT : 0u);
        ADC_ProbeSample s = {
            .timestamp_us = (uint64_t)k * 50'000ULL,
            .valid_flags = flags,
            .static_pressure_pa = ps,
            .total_pressure_pa = ps + qc,
            .tat_k = 285.0
        };
        EXPECT_TRUE(adc_feed_probe(&ctx, &s) == ADC_OK, "climb feed ok");
    }

    ADC_Output out = {};
    EXPECT_TRUE(adc_get_output(&ctx, &out) == ADC_OK, "climb output ok");
    EXPECT_TRUE(out.status == ADC_STATUS_NORMAL, "status NORMAL");
    EXPECT_NEAR(out.pressure_altitude_m, 1'050.0, 0.5, "climb final PA");
    EXPECT_NEAR(out.vertical_speed_mps, 10.0, 0.3, "climb VSI +10 m/s");
    EXPECT_TRUE(out.cas_rate_mps2 > 1.0, "positive CAS trend");

    /* QNH knob change must NOT disturb VSI or PA */
    double prev_vsi = out.vertical_speed_mps;
    EXPECT_TRUE(adc_set_qnh(&ctx, 102'325.0) == ADC_OK, "set QNH ok");
    ADC_Output out_qnh = {};
    EXPECT_TRUE(adc_get_output(&ctx, &out_qnh) == ADC_OK, "qnh output ok");
    EXPECT_NEAR(out_qnh.pressure_altitude_m, out.pressure_altitude_m, 1e-9, "PA unchanged by QNH");
    EXPECT_TRUE(out_qnh.baro_altitude_m > out.pressure_altitude_m + 70.0, "QNH shifts baro alt");
    EXPECT_NEAR(out_qnh.vertical_speed_mps, prev_vsi, 1e-9, "VSI immune to QNH");

    /* Phase 2: Steady descent -8 m/s, decelerating CAS */
    for (int k = 101; k <= 240; ++k) {
        double t_desc = (k - 100) * dt;
        double alt = 1'050.0 - 8.0 * t_desc;
        double ps = STANDARD_PRESSURE_PA * pow(1.0 - 0.0065 * alt / 288.15, 1.0 / exponent);
        double qc = 7'500.0 - 200.0 * t_desc;
        ADC_ProbeSample s = {
            .timestamp_us = (uint64_t)k * 50'000ULL,
            .valid_flags = ADC_HAS_STATIC_P | ADC_HAS_TOTAL_P | ADC_HAS_TAT,
            .static_pressure_pa = ps,
            .total_pressure_pa = ps + qc,
            .tat_k = 285.0
        };
        EXPECT_TRUE(adc_feed_probe(&ctx, &s) == ADC_OK, "descent feed ok");
    }
    EXPECT_TRUE(adc_get_output(&ctx, &out) == ADC_OK, "descent output ok");
    EXPECT_NEAR(out.vertical_speed_mps, -8.0, 0.3, "descent VSI -8 m/s");
    EXPECT_TRUE(out.cas_rate_mps2 < -0.5, "negative CAS trend");

    /* LPF smoothing check: noisy level static pressure yields much lower VSI jitter with LPF */
    ADC_Config cfg_raw = {}, cfg_lpf = {};
    adc_config_default(&cfg_raw);
    adc_config_default(&cfg_lpf);
    cfg_raw.pressure_lpf_tau_s = 0.0;
    cfg_raw.vsi_lpf_tau_s = 0.0;
    cfg_lpf.pressure_lpf_tau_s = 0.2;
    cfg_lpf.vsi_lpf_tau_s = 0.5;

    ADC_Context c_raw = {}, c_lpf = {};
    EXPECT_TRUE(adc_init(&c_raw, &cfg_raw) == ADC_OK, "raw init");
    EXPECT_TRUE(adc_init(&c_lpf, &cfg_lpf) == ADC_OK, "lpf init");

    double max_vsi_raw = 0.0, max_vsi_lpf = 0.0;
    for (int k = 0; k <= 100; ++k) {
        double noise_pa = 15.0 * test_rng_normal();
        ADC_ProbeSample s = {
            .timestamp_us = (uint64_t)k * 50'000ULL,
            .valid_flags = ADC_HAS_STATIC_P,
            .static_pressure_pa = 90'000.0 + noise_pa
        };
        EXPECT_TRUE(adc_feed_probe(&c_raw, &s) == ADC_OK, "raw feed");
        EXPECT_TRUE(adc_feed_probe(&c_lpf, &s) == ADC_OK, "lpf feed");
        ADC_Output o_raw = {}, o_lpf = {};
        EXPECT_TRUE(adc_get_output(&c_raw, &o_raw) == ADC_OK, "raw out");
        EXPECT_TRUE(adc_get_output(&c_lpf, &o_lpf) == ADC_OK, "lpf out");
        if (k > 10) {
            if (fabs(o_raw.vertical_speed_mps) > max_vsi_raw) max_vsi_raw = fabs(o_raw.vertical_speed_mps);
            if (fabs(o_lpf.vertical_speed_mps) > max_vsi_lpf) max_vsi_lpf = fabs(o_lpf.vertical_speed_mps);
        }
    }
    EXPECT_TRUE(max_vsi_lpf < max_vsi_raw * 0.25, "LPF strongly attenuates VSI noise");
    /* Supersonic Mach 3.2 stratospheric cruise (SR-71 @ ~24.4 km, Ps ~2780 Pa, TAT ~638 K) */
    ADC_Context c_sr71 = {};
    EXPECT_TRUE(adc_init(&c_sr71, &cfg) == ADC_OK, "sr71 init ok");
    double m_sr = 3.2;
    double ps_sr = 2'780.0;
    double pt_sr = ps_sr * pow(1.2 * m_sr * m_sr, 3.5) * pow(2.4 / (2.8 * m_sr * m_sr - 0.4), 2.5);
    double sat_sr = 216.65;
    double tat_sr = sat_sr * (1.0 + 0.2 * TAT_RECOVERY_FACTOR * m_sr * m_sr);
    ADC_ProbeSample sr_probe = {
        .timestamp_us = 100'000ULL,
        .valid_flags = ADC_HAS_STATIC_P | ADC_HAS_TOTAL_P | ADC_HAS_TAT,
        .static_pressure_pa = ps_sr,
        .total_pressure_pa = pt_sr,
        .tat_k = tat_sr
    };
    EXPECT_TRUE(adc_feed_probe(&c_sr71, &sr_probe) == ADC_OK, "sr71 Mach 3.2 probe accepted");
    ADC_Output o_sr = {};
    EXPECT_TRUE(adc_get_output(&c_sr71, &o_sr) == ADC_OK, "sr71 output ok");
    EXPECT_NEAR(o_sr.mach, 3.2, 1e-3, "sr71 Mach 3.2 recovered via Rayleigh solver");
    EXPECT_NEAR(o_sr.sat_k, sat_sr, 0.2, "sr71 SAT recovered from high TAT");
    EXPECT_TRUE(o_sr.tas_mps > 900.0 && o_sr.tas_mps < 980.0, "sr71 TAS realistic (~945 m/s)");
}

static void test_fault_detection_and_timeout(void) {
    ADC_Config cfg = {};
    adc_config_default(&cfg);
    cfg.pressure_lpf_tau_s = 0.0;
    cfg.probe_timeout_s = 1.0;

    ADC_Context ctx = {};
    EXPECT_TRUE(adc_init(&ctx, &cfg) == ADC_OK, "fault init ok");

    ADC_ProbeSample good = {
        .timestamp_us = 1'000'000ULL,
        .valid_flags = ADC_HAS_STATIC_P | ADC_HAS_TOTAL_P | ADC_HAS_TAT,
        .static_pressure_pa = 80'000.0,
        .total_pressure_pa = 86'000.0,
        .tat_k = 275.0
    };
    EXPECT_TRUE(adc_feed_probe(&ctx, &good) == ADC_OK, "good probe ok");

    /* Pitot blockage -> DEGRADED, static altitude preserved */
    ADC_ProbeSample blocked = {
        .timestamp_us = 1'100'000ULL,
        .valid_flags = ADC_HAS_STATIC_P | ADC_HAS_TOTAL_P,
        .static_pressure_pa = 80'000.0,
        .total_pressure_pa = 79'000.0
    };
    EXPECT_TRUE(adc_feed_probe(&ctx, &blocked) == ADC_ERR_SENSOR_FAULT, "pitot blockage flagged");

    ADC_Output out = {};
    EXPECT_TRUE(adc_get_output(&ctx, &out) == ADC_OK, "output after pitot fault");
    EXPECT_TRUE(out.status == ADC_STATUS_DEGRADED, "pitot fault -> DEGRADED");
    EXPECT_TRUE((out.valid_outputs & ADC_OUT_ALTITUDE) != 0, "altitude stays valid");
    EXPECT_TRUE((out.valid_outputs & ADC_OUT_AIRSPEED) == 0, "airspeed invalidated");

    /* Static pressure goes stale -> FAULT */
    ADC_ProbeSample only_tat = {.timestamp_us = 3'000'000ULL, .valid_flags = ADC_HAS_TAT, .tat_k = 275.0};
    EXPECT_TRUE(adc_feed_probe(&ctx, &only_tat) == ADC_ERR_SENSOR_FAULT, "stale static still faulted");
    EXPECT_TRUE(adc_get_output(&ctx, &out) == ADC_OK, "output after static timeout");
    EXPECT_TRUE(out.status == ADC_STATUS_FAULT, "stale static -> FAULT");
    EXPECT_TRUE((out.valid_outputs & ADC_OUT_ALTITUDE) == 0, "stale altitude invalidated");
}

int main(void) {
    test_stateless_formulas();
    test_defensive_errors();
    test_stateful_climb_descent_lpf_and_qnh();
    test_fault_detection_and_timeout();
    return test_finish("test_adc");
}
