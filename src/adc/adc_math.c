//===-- src/adc/adc_math.c - Stateless Air Data physics formulas -*- C23 -*-===//
//
// Part of the OpenADIRU Project, under the GPLv3
// See https://www.gnu.org/licenses/gpl-3.0.en.html#license-text for license information.
//
//===----------------------------------------------------------------------===//

#include "openadiru/adc.h"
#include <math.h>

static constexpr double ISA_SEA_LEVEL_TEMP  = 288.15;
static constexpr double ISA_TROPOPAUSE_ALT  = 11'000.0;
static constexpr double ISA_TROPOPAUSE_TEMP = 216.650;
static constexpr double ISA_LAPSE_RATE      = 0.0065;
static constexpr double ISA_GAMMA           = 1.4;

double get_pressure_altitude(double ambient_pressure, double QNH) {
    if (ambient_pressure <= 0.0 || QNH <= 0.0) return 0.0;

    constexpr double exponent =
        (UNIVERSAL_GAS_CONSTANT * ISA_LAPSE_RATE) / (STANDARD_GRAVITY * MOLAR_MASS_OF_AIR);
    double trop_ratio = pow(ISA_TROPOPAUSE_TEMP / ISA_SEA_LEVEL_TEMP, 1.0 / exponent);
    double p_ratio = ambient_pressure / QNH;

    if (p_ratio > trop_ratio) {
        return (ISA_SEA_LEVEL_TEMP / ISA_LAPSE_RATE) * (1.0 - pow(p_ratio, exponent));
    }
    return ISA_TROPOPAUSE_ALT -
           (UNIVERSAL_GAS_CONSTANT * ISA_TROPOPAUSE_TEMP / (STANDARD_GRAVITY * MOLAR_MASS_OF_AIR)) *
               log(p_ratio / trop_ratio);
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
    if (ambient_pressure <= 0.0 || total_pressure <= ambient_pressure) return 0.0;

    constexpr double b = 0.88128485;
    double impact_pressure = total_pressure - ambient_pressure;
    double a = (impact_pressure / ambient_pressure) + 1.0;

    double mach = sqrt((pow(a, 2.0 / 7.0) - 1.0) * 5.0);
    if (mach < 1.0) mach = 1.0;

    for (int iterations = 0; iterations < RAYLEIGH_EQUATION_MAX_ITER; ++iterations) {
        double m2 = mach * mach;
        double m3 = m2 * mach;
        double term = 1.0 - 1.0 / (7.0 * m2);
        if (term <= 0.0) break;
        double fx = b * sqrt(a * pow(term, 2.5)) - mach;
        double fxdx = (0.314745 * a * pow(term, 1.5)) / (sqrt(a * pow(term, 2.5)) * m3) - 1.0;
        if (fabs(fx) < RAYLEIGH_EQUATION_TOL) {
            return mach;
        }
        mach -= fx / fxdx;
    }
    return mach;
}
