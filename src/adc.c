#include "openadiru/adc.h"
#include <math.h>

double get_pressure_altitude(double ambient_pressure, double QNH) {
    double pressure_altitude;
    if (ambient_pressure > 22699.0) {
        double t0 = 288.15;
        double lapse_rate = 0.0065;
        double exponent = (UNIVERSAL_GAS_CONSTANT * lapse_rate) / (STANDARD_GRAVITY * MOLAR_MASS_OF_AIR);
        pressure_altitude = (t0 / lapse_rate) * (1.0 - pow(ambient_pressure / QNH, exponent));
    } else {
        double h0 = 11000.0;
        double t0 = 216.650;
        double p0 = 22699.0;
        pressure_altitude = h0 + (UNIVERSAL_GAS_CONSTANT * t0 / -STANDARD_GRAVITY / MOLAR_MASS_OF_AIR) *
                                     log(ambient_pressure / p0);
    }
    return pressure_altitude;
}

double get_sonic_speed(double SAT) {
    const double gamma = 1.4;
    const double R = UNIVERSAL_GAS_CONSTANT / MOLAR_MASS_OF_AIR;
    return sqrt(gamma * R * SAT);
}

double get_static_temperature(double mach, double TAT) {
    return TAT / (1.0 + 0.2 * TAT_RECOVERY_FACTOR * mach * mach);
}

double get_mach_number(double ambient_pressure, double total_pressure) {
    double impact_pressure = total_pressure - ambient_pressure;
    double mach = sqrt((pow(((impact_pressure / ambient_pressure) + 1.0), 2.0 / 7.0) - 1.0) * 5.0);
    if (mach >= 1.0) {
        mach = solve_rayleigh_equation(ambient_pressure, total_pressure);
    }
    return mach;
}

double get_calibrated_airspeed(double ambient_pressure, double total_pressure) {
    double a0 = get_sonic_speed(288.15);
    double p0 = 101325.0;
    double impact_pressure = total_pressure - ambient_pressure;
    double cas = sqrt((pow(((impact_pressure / p0) + 1.0), 2.0 / 7.0) - 1.0) * 5.0);
    if (cas > 1.0) {
        cas = solve_rayleigh_equation(p0, total_pressure);
    }
    return cas * a0;
}

double get_true_airspeed(double mach, double TAT) {
    double SAT = get_static_temperature(mach, TAT);
    double a = get_sonic_speed(SAT);
    return mach * a;
}

double get_equivalent_airspeed(double mach, double ambient_pressure) {
    double a0 = get_sonic_speed(288.15);
    double p0 = 101325.0;
    return a0 * mach * sqrt(ambient_pressure / p0);
}

double solve_rayleigh_equation(double ambient_pressure, double total_pressure) {
    const double b = 0.88128485;
    double impact_pressure = total_pressure - ambient_pressure;
    double a = (impact_pressure / ambient_pressure) + 1.0;

    int iterations = 0;
    double mach = sqrt((pow(a, 2.0 / 7.0) - 1.0) * 5.0);
    while (iterations < RAYLEIGH_EQUATION_MAX_ITER) {
        double m2 = mach * mach;
        double m3 = m2 * mach;
        double term = 1.0 - 1.0 / (7.0 * m2);
        double fx = b * sqrt(a * pow(term, 2.5)) - mach;
        double fxdx = (0.314745 * a * pow(term, 1.5)) / (sqrt(a * pow(term, 2.5)) * m3) - 1.0;
        if (fabs(fx) < RAYLEIGH_EQUATION_TOL) {
            return mach;
        }
        mach -= fx / fxdx;
        iterations += 1;
    }
    return mach;
}
