///===-- OpenADIRU/ADC.h - Air Data Calculator definition -------*-  C17 -*-===//
///
/// Part of the OpenADIRU Project, under the GPLv3
/// See https://www.gnu.org/licenses/gpl-3.0.en.html#license-text for license information.
///
///===----------------------------------------------------------------------===//
///
/// This file contains the declaration of the Air Data Calculator.
/// It receive air data from pitot-static system.
/// Output MACH, calibrated airspeed, and pressure altitude.
///
///===----------------------------------------------------------------------===//

#pragma once

#define RAYLEIGH_EQUATION_MAX_ITER 10
#define RAYLEIGH_EQUATION_TOL 0.0001

#define KELVIN 273.15
#define STANDARD_GRAVITY 9.80665
/// SI units J⋅K−1⋅mol−1
#define UNIVERSAL_GAS_CONSTANT 8.31446261815324
/// kg/mol
#define MOLAR_MASS_OF_AIR 0.0289628
/// In practice, the total air temperature probe will not perfectly recover the energy of the airflow,
/// and the temperature rise may not be entirely due to adiabatic process.
/// In this case, an empirical recovery factor(less than 1) may be introduced to compensate
/// Platinum wire ratiometer thermometer("flush bulb type") : e ≈ 0.75 − 0.9
/// Double platinum tube ratiometer thermometer("TAT probe") : e ≈ 1
#define TAT_RECOVERY_FACTOR 1.0

extern "C" {
    /// <summary>
    /// Calculate pressure altitude from given static pressure.
    /// Inaccurate if altitude higher than 20000m
    /// </summary>
    /// <param name="pressure">Reading from static pressure probe in pascal</param>
    /// <param name="QNH">Altimeter setting in pascal</param>
    /// <returns>Pressure altitude in standard atmosphere in meter.</returns>
    double get_pressure_altitude(double ambient_pressure, double QNH);

    /// <summary>
    /// Calculate Speed of sound by given ambient air temperature
    /// </summary>
    /// <param name="SAT"> in Kelvin</param>
    /// <returns>Speed of sound in m/s</returns>
    double get_sonic_speed(double SAT);

    /// <summary>
    ///
    /// </summary>
    /// <param name="mach"></param>
    /// <param name="TAT">total temperature from TAT probe in kelvin</param>
    /// <returns>Static air temperature in kelvin (SAT)</returns>
    double get_static_temperature(double mach, double TAT);

    /// <summary>
    /// Calculate Mach number by given ambient pressure and total pressure probe.
    /// </summary>
    /// <param name="ambient_pressure"> in pascal</param>
    /// <param name="total_pressure">in pascal</param>
    /// <returns></returns>
    double get_mach_number(double ambient_pressure, double total_pressure);

    /// <summary>
    /// Calculate calibrated airspeed by given ambient pressure and total pressure probe.
    /// </summary>
    /// <param name="ambient_pressure">in pascal</param>
    /// <param name="total_pressure">in pascal</param>
    /// <returns>CAS in m/s</returns>
    double get_calibrated_airspeed(double ambient_pressure, double total_pressure);

    /// <summary>
    /// Calculate ture airspeed  by given mach and total air temperature
    /// </summary>
    /// <param name="mach"></param>
    /// <param name="TAT">total temperature from TAT probe in kelvin</param>
    /// <returns>TAS at m/s</returns>
    double get_true_airspeed(double mach, double TAT);

    /// <summary>
    /// Calculate equivalent airspeed  by given mach and static pressure.
    /// </summary>
    /// <param name="mach"></param>
    /// <param name="ambient_pressure">in pascal</param>
    /// <returns>EAS in m/s</returns>
    double get_equivalent_airspeed(double mach, double ambient_pressure);

    double solve_rayleigh_equation(double ambient_pressure, double total_pressure);
}