//===-- src/adc/adc.c - Stateful Air Data Reference (ADR) -------*- C23 -*-===//
//
// Part of the OpenADIRU Project, under the GPLv3
// See https://www.gnu.org/licenses/gpl-3.0.en.html#license-text for license information.
//
//===----------------------------------------------------------------------===//

#include "openadiru/adc.h"
#include <math.h>

static constexpr double MIN_STATIC_P_PA = 500.0;
static constexpr double MAX_STATIC_P_PA = 150'000.0;
static constexpr double MIN_TOTAL_P_PA  = 500.0;
static constexpr double MAX_TOTAL_P_PA  = 500'000.0;
static constexpr double MIN_TAT_K       = 150.0;
static constexpr double MAX_TAT_K       = 850.0; /* Covers supersonic high-altitude cruise up to ~Mach 3.8 */
static constexpr double MIN_QNH_PA      = 80'000.0;
static constexpr double MAX_QNH_PA      = 115'000.0;
static constexpr double PITOT_FAULT_MARGIN_PA = 200.0;

static double lpf_step(double prev, double raw, double dt_s, double tau_s) {
    if (tau_s <= 0.0 || dt_s <= 0.0) return raw;
    double alpha = dt_s / (tau_s + dt_s);
    return prev + alpha * (raw - prev);
}

static bool probe_is_stale(uint64_t now_us, uint64_t last_us, bool has_sample, double timeout_s) {
    if (!has_sample) return true;
    if (timeout_s <= 0.0 || now_us <= last_us) return false;
    return ((double)(now_us - last_us) * 1.0e-6) > timeout_s;
}

static void adc_recompute_status(ADC_Context *ctx) {
    uint64_t now = ctx->last_update_us;
    double timeout = ctx->cfg.probe_timeout_s;

    bool static_stale = probe_is_stale(now, ctx->last_static_p_us, ctx->has_static_p, timeout);
    bool total_stale  = probe_is_stale(now, ctx->last_total_p_us, ctx->has_total_p, timeout);
    bool tat_stale    = probe_is_stale(now, ctx->last_tat_us, ctx->has_tat, timeout);

    if (static_stale) {
        ctx->status = ADC_STATUS_FAULT;
    } else if (ctx->pitot_fault || total_stale || tat_stale) {
        ctx->status = ADC_STATUS_DEGRADED;
    } else {
        ctx->status = ADC_STATUS_NORMAL;
    }
}

void adc_config_default(ADC_Config *cfg) {
    if (cfg == nullptr) return;
    *cfg = (ADC_Config){
        .tat_recovery_factor = TAT_RECOVERY_FACTOR,
        .default_qnh_pa      = STANDARD_PRESSURE_PA,
        .pressure_lpf_tau_s  = 0.05,
        .vsi_lpf_tau_s       = 0.5,
        .cas_rate_lpf_tau_s  = 0.5,
        .probe_timeout_s     = 2.0
    };
}

int adc_init(ADC_Context *ctx, const ADC_Config *cfg) {
    if (ctx == nullptr) return ADC_ERR_NULL_ARG;

    *ctx = (ADC_Context){};
    if (cfg != nullptr) {
        ctx->cfg = *cfg;
    } else {
        adc_config_default(&ctx->cfg);
    }

    if (ctx->cfg.tat_recovery_factor <= 0.0 || ctx->cfg.tat_recovery_factor > 1.2) {
        ctx->cfg.tat_recovery_factor = TAT_RECOVERY_FACTOR;
    }
    if (ctx->cfg.default_qnh_pa < MIN_QNH_PA || ctx->cfg.default_qnh_pa > MAX_QNH_PA) {
        ctx->cfg.default_qnh_pa = STANDARD_PRESSURE_PA;
    }

    ctx->qnh_pa = ctx->cfg.default_qnh_pa;
    ctx->status = ADC_STATUS_DEGRADED; /* Waiting for initial probe samples */
    return ADC_OK;
}

int adc_set_qnh(ADC_Context *ctx, double qnh_pa) {
    if (ctx == nullptr) return ADC_ERR_NULL_ARG;
    if (ctx->status == ADC_STATUS_UNINITIALIZED) return ADC_ERR_NOT_INITIALIZED;
    if (!isfinite(qnh_pa) || qnh_pa < MIN_QNH_PA || qnh_pa > MAX_QNH_PA) {
        return ADC_ERR_INVALID_DATA;
    }
    ctx->qnh_pa = qnh_pa;
    return ADC_OK;
}

int adc_set_qnh_std(ADC_Context *ctx) {
    return adc_set_qnh(ctx, STANDARD_PRESSURE_PA);
}

int adc_feed_probe(ADC_Context *ctx, const ADC_ProbeSample *sample) {
    if (ctx == nullptr || sample == nullptr) return ADC_ERR_NULL_ARG;
    if (ctx->status == ADC_STATUS_UNINITIALIZED) return ADC_ERR_NOT_INITIALIZED;
    if (sample->valid_flags == 0) return ADC_ERR_INVALID_DATA;

    if (ctx->last_update_us > 0 && sample->timestamp_us < ctx->last_update_us) {
        return ADC_ERR_INVALID_DT;
    }

    bool updated_static = false;
    bool updated_total  = false;
    double dt_static = 0.0;
    double dt_airspeed = 0.0;

    if (sample->valid_flags & ADC_HAS_STATIC_P) {
        double ps = sample->static_pressure_pa;
        if (!isfinite(ps) || ps < MIN_STATIC_P_PA || ps > MAX_STATIC_P_PA) {
            return ADC_ERR_INVALID_DATA;
        }
        if (ctx->has_static_p && sample->timestamp_us > ctx->last_static_p_us) {
            dt_static = (double)(sample->timestamp_us - ctx->last_static_p_us) * 1.0e-6;
            ctx->static_pressure_pa = lpf_step(ctx->static_pressure_pa, ps, dt_static, ctx->cfg.pressure_lpf_tau_s);
        } else {
            ctx->static_pressure_pa = ps;
        }
        ctx->last_static_p_us = sample->timestamp_us;
        ctx->has_static_p = true;
        updated_static = true;
    }

    if (sample->valid_flags & ADC_HAS_TOTAL_P) {
        double pt = sample->total_pressure_pa;
        if (!isfinite(pt) || pt < MIN_TOTAL_P_PA || pt > MAX_TOTAL_P_PA) {
            return ADC_ERR_INVALID_DATA;
        }
        if (ctx->has_total_p && sample->timestamp_us > ctx->last_total_p_us) {
            dt_airspeed = (double)(sample->timestamp_us - ctx->last_total_p_us) * 1.0e-6;
            ctx->total_pressure_pa = lpf_step(ctx->total_pressure_pa, pt, dt_airspeed, ctx->cfg.pressure_lpf_tau_s);
        } else {
            ctx->total_pressure_pa = pt;
        }
        ctx->last_total_p_us = sample->timestamp_us;
        ctx->has_total_p = true;
        updated_total = true;
    }

    if (sample->valid_flags & ADC_HAS_TAT) {
        double tat = sample->tat_k;
        if (!isfinite(tat) || tat < MIN_TAT_K || tat > MAX_TAT_K) {
            return ADC_ERR_INVALID_DATA;
        }
        ctx->tat_k = tat;
        ctx->last_tat_us = sample->timestamp_us;
        ctx->has_tat = true;
    }

    if (sample->valid_flags & ADC_HAS_AOA) {
        if (!isfinite(sample->aoa_deg)) return ADC_ERR_INVALID_DATA;
        ctx->aoa_deg = sample->aoa_deg;
        ctx->last_aoa_us = sample->timestamp_us;
        ctx->has_aoa = true;
    }

    ctx->last_update_us = sample->timestamp_us;

    /* Barometric VSI is derived from standard pressure altitude (immune to QNH knob changes) */
    if (updated_static) {
        double pa = get_pressure_altitude(ctx->static_pressure_pa, STANDARD_PRESSURE_PA);
        if (ctx->has_prev_alt && dt_static > 1.0e-4) {
            double raw_vsi = (pa - ctx->prev_pressure_alt_m) / dt_static;
            ctx->vertical_speed_mps = lpf_step(ctx->vertical_speed_mps, raw_vsi, dt_static, ctx->cfg.vsi_lpf_tau_s);
        }
        ctx->prev_pressure_alt_m = pa;
        ctx->has_prev_alt = true;
    }

    /* Pitot plausibility check & CAS trend rate */
    if (ctx->has_static_p && ctx->has_total_p) {
        ctx->pitot_fault = (ctx->total_pressure_pa < ctx->static_pressure_pa - PITOT_FAULT_MARGIN_PA);
        if (!ctx->pitot_fault && (updated_total || updated_static)) {
            double dt_cas = (dt_airspeed > 0.0) ? dt_airspeed : dt_static;
            double cas = get_calibrated_airspeed(ctx->static_pressure_pa, ctx->total_pressure_pa);
            if (ctx->has_prev_cas && dt_cas > 1.0e-4) {
                double raw_rate = (cas - ctx->prev_cas_mps) / dt_cas;
                ctx->cas_rate_mps2 = lpf_step(ctx->cas_rate_mps2, raw_rate, dt_cas, ctx->cfg.cas_rate_lpf_tau_s);
            }
            ctx->prev_cas_mps = cas;
            ctx->has_prev_cas = true;
        }
    }

    adc_recompute_status(ctx);
    return ctx->pitot_fault ? ADC_ERR_SENSOR_FAULT : ADC_OK;
}

int adc_get_output(const ADC_Context *ctx, ADC_Output *out) {
    if (ctx == nullptr || out == nullptr) return ADC_ERR_NULL_ARG;
    if (ctx->status == ADC_STATUS_UNINITIALIZED) return ADC_ERR_NOT_INITIALIZED;

    uint64_t now = ctx->last_update_us;
    double timeout = ctx->cfg.probe_timeout_s;

    bool static_ok = !probe_is_stale(now, ctx->last_static_p_us, ctx->has_static_p, timeout);
    bool total_ok  = !probe_is_stale(now, ctx->last_total_p_us, ctx->has_total_p, timeout) && !ctx->pitot_fault;
    bool tat_ok    = !probe_is_stale(now, ctx->last_tat_us, ctx->has_tat, timeout);
    bool aoa_ok    = !probe_is_stale(now, ctx->last_aoa_us, ctx->has_aoa, timeout);

    *out = (ADC_Output){
        .timestamp_us       = now,
        .status             = ctx->status,
        .qnh_pa             = ctx->qnh_pa,
        .static_pressure_pa = ctx->static_pressure_pa,
        .total_pressure_pa  = ctx->total_pressure_pa
    };

    if (static_ok) {
        out->valid_outputs       |= ADC_OUT_ALTITUDE;
        out->pressure_altitude_m  = get_pressure_altitude(ctx->static_pressure_pa, STANDARD_PRESSURE_PA);
        out->baro_altitude_m      = get_pressure_altitude(ctx->static_pressure_pa, ctx->qnh_pa);
        out->vertical_speed_mps   = ctx->vertical_speed_mps;
    }

    if (static_ok && total_ok) {
        out->valid_outputs |= ADC_OUT_AIRSPEED;
        out->mach           = get_mach_number(ctx->static_pressure_pa, ctx->total_pressure_pa);
        out->cas_mps        = get_calibrated_airspeed(ctx->static_pressure_pa, ctx->total_pressure_pa);
        out->eas_mps        = get_equivalent_airspeed(out->mach, ctx->static_pressure_pa);
        out->cas_rate_mps2  = ctx->cas_rate_mps2;
    }

    if (tat_ok) {
        out->tat_k = ctx->tat_k;
        if (out->valid_outputs & ADC_OUT_AIRSPEED) {
            out->valid_outputs   |= ADC_OUT_TEMP_TAS;
            out->sat_k            = get_static_temperature_ex(out->mach, ctx->tat_k, ctx->cfg.tat_recovery_factor);
            out->sonic_speed_mps  = get_sonic_speed(out->sat_k);
            out->tas_mps          = out->mach * out->sonic_speed_mps;
        }
    }

    if (aoa_ok) {
        out->valid_outputs |= ADC_OUT_AOA;
        out->aoa_deg        = ctx->aoa_deg;
    }

    return ADC_OK;
}
