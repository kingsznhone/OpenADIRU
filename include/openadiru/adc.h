//===-- openadiru/adc.h - Air Data Calculator definition --------*- C17 -*-===//
//
// Part of the OpenADIRU Project, under the GPLv3
// See https://www.gnu.org/licenses/gpl-3.0.en.html#license-text for license information.
//
//===----------------------------------------------------------------------===//

#ifndef OPENADIRU_ADC_H
#define OPENADIRU_ADC_H

#include "openadiru/export.h"

#define RAYLEIGH_EQUATION_MAX_ITER 10
#define RAYLEIGH_EQUATION_TOL 0.0001

#define KELVIN 273.15
#define STANDARD_GRAVITY 9.80665
#define UNIVERSAL_GAS_CONSTANT 8.31446261815324
#define MOLAR_MASS_OF_AIR 0.0289628
#define TAT_RECOVERY_FACTOR 1.0

#ifdef __cplusplus
extern "C" {
#endif

OPENADIRU_API double get_pressure_altitude(double ambient_pressure, double QNH);
OPENADIRU_API double get_sonic_speed(double SAT);
OPENADIRU_API double get_static_temperature(double mach, double TAT);
OPENADIRU_API double get_mach_number(double ambient_pressure, double total_pressure);
OPENADIRU_API double get_calibrated_airspeed(double ambient_pressure, double total_pressure);
OPENADIRU_API double get_true_airspeed(double mach, double TAT);
OPENADIRU_API double get_equivalent_airspeed(double mach, double ambient_pressure);
OPENADIRU_API double solve_rayleigh_equation(double ambient_pressure, double total_pressure);

#ifdef __cplusplus
}
#endif

#endif /* OPENADIRU_ADC_H */
