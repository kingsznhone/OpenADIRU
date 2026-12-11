//===-- openadiru/adc.h - Air Data Computer & Reference (ADR) ---*- C23 -*-===//
//
// Part of the OpenADIRU Project, under the GPLv3
// See https://www.gnu.org/licenses/gpl-3.0.en.html#license-text for license information.
//
//===----------------------------------------------------------------------===//
///
/// Two-layer Air Data module:
///   1. Stateless physical formulas (ISA altitude, Mach, CAS, EAS, TAS, SAT).
///   2. Stateful ADR context (ADC_Context) accepting asynchronous probe packets
///      (static pressure, pitot total pressure, TAT, AOA) and QNH settings,
///      computing filtered altitudes, barometric VSI, CAS trend rate, and
///      sensor health / pitot-fault status.
///
//===----------------------------------------------------------------------===//

#ifndef OPENADIRU_ADC_H
#define OPENADIRU_ADC_H

#include "openadiru/export.h"
#include <stddef.h>

#define RAYLEIGH_EQUATION_MAX_ITER 10
#define RAYLEIGH_EQUATION_TOL      0.0001

#define KELVIN                 273.15
#define STANDARD_GRAVITY       9.80665
#define STANDARD_PRESSURE_PA   101'325.0
#define UNIVERSAL_GAS_CONSTANT 8.31446261815324
#define MOLAR_MASS_OF_AIR      0.0289644
#define TAT_RECOVERY_FACTOR    1.0

#ifdef __cplusplus
extern "C" {
#endif

/* -------------------------------------------------------------------------- */
/* Layer 1: Stateless Air Data physics formulas                               */
/* -------------------------------------------------------------------------- */

OPENADIRU_API void get_isa_atmosphere(double altitude_m, double *pressure_pa, double *temperature_k);
[[nodiscard]] OPENADIRU_API double get_pressure_altitude(double ambient_pressure, double QNH);
[[nodiscard]] OPENADIRU_API double get_sonic_speed(double SAT);
[[nodiscard]] OPENADIRU_API double get_static_temperature(double mach, double TAT);
[[nodiscard]] OPENADIRU_API double get_static_temperature_ex(double mach, double TAT, double recovery_factor);
[[nodiscard]] OPENADIRU_API double get_mach_number(double ambient_pressure, double total_pressure);
[[nodiscard]] OPENADIRU_API double get_calibrated_airspeed(double ambient_pressure, double total_pressure);
[[nodiscard]] OPENADIRU_API double get_true_airspeed(double mach, double TAT);
[[nodiscard]] OPENADIRU_API double get_true_airspeed_ex(double mach, double TAT, double recovery_factor);
[[nodiscard]] OPENADIRU_API double get_equivalent_airspeed(double mach, double ambient_pressure);
[[nodiscard]] OPENADIRU_API double solve_rayleigh_equation(double ambient_pressure, double total_pressure);

/* -------------------------------------------------------------------------- */
/* Layer 2: Stateful Air Data Reference (ADR) module                          */
/* -------------------------------------------------------------------------- */

typedef enum ADC_Error OPENADIRU_ENUM_BASE(int32_t) {
    ADC_OK = 0,
    ADC_ERR_NULL_ARG = -1,
    ADC_ERR_NOT_INITIALIZED = -2,
    ADC_ERR_INVALID_DATA = -3,
    ADC_ERR_INVALID_DT = -4,
    ADC_ERR_SENSOR_FAULT = -5
} ADC_Error;

typedef enum ADC_Status OPENADIRU_ENUM_BASE(uint8_t) {
    ADC_STATUS_UNINITIALIZED = 0,
    ADC_STATUS_NORMAL = 1,   /* All core probes (Ps, Pt, TAT) healthy */
    ADC_STATUS_DEGRADED = 2, /* Partial data (e.g. pitot fault or missing TAT) */
    ADC_STATUS_FAULT = 3     /* Critical static pressure unavailable/timed out */
} ADC_Status;

enum ADC_ProbeFlags OPENADIRU_ENUM_BASE(uint32_t) {
    ADC_HAS_STATIC_P = 1u << 0, /* static_pressure_pa valid */
    ADC_HAS_TOTAL_P  = 1u << 1, /* total_pressure_pa valid */
    ADC_HAS_TAT      = 1u << 2, /* tat_k valid */
    ADC_HAS_AOA      = 1u << 3  /* aoa_deg valid */
};

enum ADC_OutputFlags OPENADIRU_ENUM_BASE(uint32_t) {
    ADC_OUT_ALTITUDE = 1u << 0, /* pressure_altitude_m, baro_altitude_m, vertical_speed_mps valid */
    ADC_OUT_AIRSPEED = 1u << 1, /* mach, cas_mps, eas_mps, cas_rate_mps2 valid */
    ADC_OUT_TEMP_TAS = 1u << 2, /* tat_k, sat_k, sonic_speed_mps, tas_mps valid */
    ADC_OUT_AOA      = 1u << 3  /* aoa_deg valid */
};

/* Generic external air-data probe packet (push-driven, supports async rates) */
typedef struct ADC_ProbeSample {
    uint64_t timestamp_us;
    uint32_t valid_flags;        /* Bitwise OR of ADC_ProbeFlags */
    double   static_pressure_pa; /* Static port pressure (Pa) */
    double   total_pressure_pa;  /* Pitot total pressure (Pa) */
    double   tat_k;              /* Total Air Temperature (K) */
    double   aoa_deg;            /* Angle of Attack (deg) */
} ADC_ProbeSample;

/*
 * Optional Static Source Error Correction (SSEC) callback & 2D Mach-AOA LUT.
 * Returns dimensionless static pressure error coefficient:
 *   Delta_Cp = (Ps_measured - Ps_true) / (Pt - Ps_measured)
 * so true free-stream static pressure is recovered as:
 *   Ps_true = Ps_measured - Delta_Cp * (Pt - Ps_measured).
 */
typedef double (*ADC_SsecFn)(double mach_ind, double aoa_deg, void *user_ctx);

typedef struct ADC_SsecLut {
    const double *mach_grid;  /* Increasing indicated Mach breakpoints [mach_count] */
    size_t        mach_count; /* >= 1 */
    const double *aoa_grid;   /* Increasing AOA breakpoints in deg [aoa_count] (nullable if aoa_count == 1) */
    size_t        aoa_count;  /* >= 1 */
    const double *delta_cp;   /* Row-major [mach_count * aoa_count] Delta_Cp table */
} ADC_SsecLut;

typedef struct ADC_Config {
    double     tat_recovery_factor; /* TAT probe recovery factor (0.75..1.0, default 1.0) */
    double     default_qnh_pa;      /* Initial altimeter setting (Pa, default 101325.0) */
    double     pressure_lpf_tau_s;  /* First-order LPF time constant for Ps/Pt (s; <=0 off) */
    double     vsi_lpf_tau_s;       /* First-order LPF time constant for baro VSI (s; <=0 off) */
    double     cas_rate_lpf_tau_s;  /* First-order LPF time constant for CAS trend (s; <=0 off) */
    double     probe_timeout_s;     /* Probe staleness timeout (s; <=0 off) */
    ADC_SsecFn ssec_fn;             /* Optional SSEC callback (nullptr = disabled) */
    void      *ssec_ctx;            /* User context passed to ssec_fn (e.g. const ADC_SsecLut *) */
} ADC_Config;

typedef struct ADC_Context {
    ADC_Config cfg;
    ADC_Status status;
    double     qnh_pa;

    uint64_t last_update_us;
    uint64_t last_static_p_us;
    uint64_t last_total_p_us;
    uint64_t last_tat_us;
    uint64_t last_aoa_us;

    bool has_static_p;
    bool has_total_p;
    bool has_tat;
    bool has_aoa;
    bool pitot_fault;

    double static_pressure_pa;
    double total_pressure_pa;
    double tat_k;
    double aoa_deg;

    bool   has_prev_alt;
    double prev_pressure_alt_m;
    double vertical_speed_mps;

    bool   has_prev_cas;
    double prev_cas_mps;
    double cas_rate_mps2;
} ADC_Context;

typedef struct ADC_Output {
    uint64_t   timestamp_us;
    ADC_Status status;
    uint32_t   valid_outputs;      /* Bitwise OR of ADC_OutputFlags */

    double     qnh_pa;
    double     static_pressure_pa;
    double     total_pressure_pa;

    double     pressure_altitude_m;/* Standard altitude referenced to 101325 Pa (m) */
    double     baro_altitude_m;    /* Barometric altitude referenced to QNH (m) */
    double     vertical_speed_mps; /* Barometric vertical speed (m/s, positive UP) */

    double     mach;
    double     cas_mps;
    double     eas_mps;
    double     tas_mps;
    double     cas_rate_mps2;      /* Calibrated airspeed rate of change (m/s^2) */

    double     tat_k;
    double     sat_k;
    double     sonic_speed_mps;
    double     aoa_deg;
    double     ssec_delta_p_pa;    /* Applied SSEC static correction Ps_corr - Ps_meas (Pa) */
} ADC_Output;

[[nodiscard]] OPENADIRU_API double adc_ssec_lut_eval(double mach_ind, double aoa_deg, void *lut_ctx);

OPENADIRU_API void adc_config_default(ADC_Config *cfg);
[[nodiscard]] OPENADIRU_API int adc_init(ADC_Context *ctx, const ADC_Config *cfg);
[[nodiscard]] OPENADIRU_API int adc_set_qnh(ADC_Context *ctx, double qnh_pa);
[[nodiscard]] OPENADIRU_API int adc_set_qnh_std(ADC_Context *ctx);
[[nodiscard]] OPENADIRU_API int adc_feed_probe(ADC_Context *ctx, const ADC_ProbeSample *sample);
[[nodiscard]] OPENADIRU_API int adc_get_output(const ADC_Context *ctx, ADC_Output *out);

#ifdef __cplusplus
}
#endif

#endif /* OPENADIRU_ADC_H */
