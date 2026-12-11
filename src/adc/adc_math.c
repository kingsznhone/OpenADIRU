//===-- src/adc/adc_math.c - Stateless Air Data physics formulas -*- C23 -*-===//
//
// Part of the OpenADIRU Project, under the GPLv3
// See https://www.gnu.org/licenses/gpl-3.0.en.html#license-text for license information.
//
//===----------------------------------------------------------------------===//

#include "openadiru/adc.h"
#include <math.h>

static constexpr double ISA_SEA_LEVEL_TEMP = 288.15;
static constexpr double ISA_GAMMA          = 1.4;
static constexpr double ISA_EULER_E        = 2.71828182845904523536;
static constexpr double ISA_GRAV_MOLAR_R =
    (STANDARD_GRAVITY * MOLAR_MASS_OF_AIR) / UNIVERSAL_GAS_CONSTANT;

typedef struct IsaLayer {
    double base_alt_m;
    double base_temp_k;
    double lapse_k_per_m; /* dT / dH (negative when cooling with altitude) */
} IsaLayer;

/* USSA 1976 / ICAO Doc 7488 geopotential layers (0..84.852 km + isothermal cap) */
static constexpr IsaLayer ISA_LAYERS[] = {
    {     0.0, 288.150, -0.0065 }, /* 0: Troposphere        ( 0 - 11 km) */
    {11'000.0, 216.650,  0.0    }, /* 1: Lower Stratosphere (11 - 20 km) */
    {20'000.0, 216.650,  0.0010 }, /* 2: Stratosphere I     (20 - 32 km) */
    {32'000.0, 228.650,  0.0028 }, /* 3: Stratosphere II    (32 - 47 km) */
    {47'000.0, 270.650,  0.0    }, /* 4: Stratopause        (47 - 51 km) */
    {51'000.0, 270.650, -0.0028 }, /* 5: Mesosphere I       (51 - 71 km) */
    {71'000.0, 214.650, -0.0020 }, /* 6: Mesosphere II      (71 - 84.852 km) */
    {84'852.0, 186.946,  0.0    }  /* 7: Isothermal cap     (> 84.852 km) */
};
static constexpr int ISA_LAYER_COUNT = (int)(sizeof(ISA_LAYERS) / sizeof(ISA_LAYERS[0]));

static double isa_layer_pressure_ratio(double dh_m, double base_temp_k, double lapse) {
    if (lapse == 0.0) {
        return pow(ISA_EULER_E, -(ISA_GRAV_MOLAR_R * dh_m) / base_temp_k);
    }
    double t = base_temp_k + lapse * dh_m;
    if (t <= 1.0) t = 1.0;
    return pow(t / base_temp_k, -ISA_GRAV_MOLAR_R / lapse);
}

void get_isa_atmosphere(double altitude_m, double *pressure_pa, double *temperature_k) {
    if (!isfinite(altitude_m)) altitude_m = 0.0;

    double p_ratio = 1.0;
    int idx = 0;
    if (altitude_m >= 0.0) {
        for (int i = 0; i < ISA_LAYER_COUNT - 1; ++i) {
            if (altitude_m <= ISA_LAYERS[i + 1].base_alt_m) {
                idx = i;
                break;
            }
            double dh_layer = ISA_LAYERS[i + 1].base_alt_m - ISA_LAYERS[i].base_alt_m;
            p_ratio *= isa_layer_pressure_ratio(dh_layer, ISA_LAYERS[i].base_temp_k, ISA_LAYERS[i].lapse_k_per_m);
            idx = i + 1;
        }
    }

    double dh = altitude_m - ISA_LAYERS[idx].base_alt_m;
    double temp = ISA_LAYERS[idx].base_temp_k + ISA_LAYERS[idx].lapse_k_per_m * dh;
    if (temp < 1.0) temp = 1.0;
    p_ratio *= isa_layer_pressure_ratio(dh, ISA_LAYERS[idx].base_temp_k, ISA_LAYERS[idx].lapse_k_per_m);

    if (pressure_pa != nullptr)   *pressure_pa   = STANDARD_PRESSURE_PA * p_ratio;
    if (temperature_k != nullptr) *temperature_k = temp;
}

double get_pressure_altitude(double ambient_pressure, double QNH) {
    if (!isfinite(ambient_pressure) || !isfinite(QNH) || ambient_pressure <= 0.0 || QNH <= 0.0) {
        return 0.0;
    }

    double p_ratio = ambient_pressure / QNH;
    double r_curr  = 1.0;

    for (int i = 0; i < ISA_LAYER_COUNT; ++i) {
        bool in_layer = (i == ISA_LAYER_COUNT - 1);
        double r_next = 0.0;
        if (!in_layer) {
            double dh_layer = ISA_LAYERS[i + 1].base_alt_m - ISA_LAYERS[i].base_alt_m;
            r_next = r_curr * isa_layer_pressure_ratio(dh_layer, ISA_LAYERS[i].base_temp_k,
                                                       ISA_LAYERS[i].lapse_k_per_m);
            in_layer = (p_ratio >= r_next);
        }

        if (in_layer) {
            double h_base = ISA_LAYERS[i].base_alt_m;
            double t_base = ISA_LAYERS[i].base_temp_k;
            double lapse  = ISA_LAYERS[i].lapse_k_per_m;
            double rel    = p_ratio / r_curr;
            if (lapse == 0.0) {
                return h_base - (t_base / ISA_GRAV_MOLAR_R) * log(rel);
            }
            return h_base + (t_base / lapse) * (pow(rel, -lapse / ISA_GRAV_MOLAR_R) - 1.0);
        }

        r_curr = r_next;
    }

    return 0.0;
}

double get_sonic_speed(double SAT) {
    if (SAT <= 0.0) return 0.0;
    constexpr double R = UNIVERSAL_GAS_CONSTANT / MOLAR_MASS_OF_AIR;
    return sqrt(ISA_GAMMA * R * SAT);
}

double get_static_temperature_ex(double mach, double TAT, double recovery_factor) {
    return TAT / (1.0 + 0.2 * recovery_factor * mach * mach);
}

double get_static_temperature(double mach, double TAT) {
    return get_static_temperature_ex(mach, TAT, TAT_RECOVERY_FACTOR);
}

double get_mach_number(double ambient_pressure, double total_pressure) {
    if (ambient_pressure <= 0.0 || total_pressure <= ambient_pressure) return 0.0;

    double impact_pressure = total_pressure - ambient_pressure;
    double mach = sqrt((pow((impact_pressure / ambient_pressure) + 1.0, 2.0 / 7.0) - 1.0) * 5.0);
    if (mach >= 1.0) {
        mach = solve_rayleigh_equation(ambient_pressure, total_pressure);
    }
    return mach;
}

double get_calibrated_airspeed(double ambient_pressure, double total_pressure) {
    if (total_pressure <= ambient_pressure) return 0.0;

    double a0 = get_sonic_speed(ISA_SEA_LEVEL_TEMP);
    double impact_pressure = total_pressure - ambient_pressure;
    double cas_mach = sqrt((pow((impact_pressure / STANDARD_PRESSURE_PA) + 1.0, 2.0 / 7.0) - 1.0) * 5.0);
    if (cas_mach >= 1.0) {
        /* Supersonic CAS uses sea-level static P0 with measured impact pressure qc */
        cas_mach = solve_rayleigh_equation(STANDARD_PRESSURE_PA, STANDARD_PRESSURE_PA + impact_pressure);
    }
    return cas_mach * a0;
}

double get_true_airspeed_ex(double mach, double TAT, double recovery_factor) {
    double sat = get_static_temperature_ex(mach, TAT, recovery_factor);
    return mach * get_sonic_speed(sat);
}

double get_true_airspeed(double mach, double TAT) {
    return get_true_airspeed_ex(mach, TAT, TAT_RECOVERY_FACTOR);
}

double get_equivalent_airspeed(double mach, double ambient_pressure) {
    if (ambient_pressure <= 0.0 || mach <= 0.0) return 0.0;
    double a0 = get_sonic_speed(ISA_SEA_LEVEL_TEMP);
    return a0 * mach * sqrt(ambient_pressure / STANDARD_PRESSURE_PA);
}

double solve_rayleigh_equation(double ambient_pressure, double total_pressure) {
    if (!isfinite(ambient_pressure) || !isfinite(total_pressure) ||
        ambient_pressure <= 0.0 || total_pressure <= ambient_pressure) {
        return 0.0;
    }

    /*
     * Exact Rayleigh supersonic Pitot normal-shock equation for gamma = 1.4:
     *   M = b * sqrt(a) * (1 - 1 / (7 * M^2))^(5/4)
     * where a = Pt / Ps and b = sqrt(5^(7/2) * 7^(5/2) / 6^6).
     * For a >= (6/5)^(7/2), f(M) = g(M) - M has a unique root strictly bracketed
     * in [1.0, b * sqrt(a)] with exact derivative:
     *   f'(M) = (5/14) * g(M) / ((1 - 1 / (7 * M^2)) * M^3) - 1.
     */
    constexpr double sonic_ratio = 1.892929158737854;  /* (6/5)^(7/2) */
    constexpr double b           = 0.8812848510480497; /* sqrt(5^3.5 * 7^2.5 / 6^6) */
    constexpr double deriv_coeff = 5.0 / 14.0;

    double a = total_pressure / ambient_pressure;
    if (a <= sonic_ratio) {
        return sqrt((pow(a, 2.0 / 7.0) - 1.0) * 5.0);
    }

    double b_sqrt_a = b * sqrt(a);
    double lo = 1.0;
    double hi = (b_sqrt_a > 1.0) ? b_sqrt_a : 1.0;
    double mach = 0.5 * (lo + hi);

    for (int iterations = 0; iterations < RAYLEIGH_EQUATION_MAX_ITER; ++iterations) {
        double m2 = mach * mach;
        double term = 1.0 - 1.0 / (7.0 * m2);
        if (term <= 1.0e-12) {
            mach = 0.5 * (lo + hi);
            continue;
        }

        double g_val = b_sqrt_a * term * sqrt(sqrt(term)); /* b*sqrt(a)*term^(5/4) */
        double fx = g_val - mach;
        if (fabs(fx) < RAYLEIGH_EQUATION_TOL) {
            return mach;
        }

        if (fx > 0.0) {
            lo = mach;
        } else {
            hi = mach;
        }

        double fxdx = (deriv_coeff * g_val) / (term * m2 * mach) - 1.0;
        double next_mach;
        if (!isfinite(fxdx) || fabs(fxdx) < 1.0e-12) {
            next_mach = 0.5 * (lo + hi);
        } else {
            next_mach = mach - fx / fxdx;
            if (!isfinite(next_mach) || next_mach <= lo || next_mach >= hi) {
                next_mach = 0.5 * (lo + hi);
            }
        }
        if (fabs(next_mach - mach) < RAYLEIGH_EQUATION_TOL * 0.1) {
            return next_mach;
        }
        mach = next_mach;
    }
    return mach;
}
