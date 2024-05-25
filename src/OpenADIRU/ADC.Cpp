#include "ADC.h"
#include "math.h"

// https://aviation.stackexchange.com/questions/26036/how-can-true-altitude-be-calculated-from-pressure-altitude-temperature-and-alti
// https://www.mide.com/air-pressure-at-altitude-calculator
double get_pressure_altitude(double ambient_pressure, double QNH)
{
    double pressure_altitude;
    if (ambient_pressure > 22699) {
        // temperature at sea level ISA.
        double t0 = 288.15;
        // temperature lapse rate in 0-11000m ISA (Kelvin/m)
        double lapse_rate = 0.0065;
        double exponent = (UNIVERSAL_GAS_CONSTANT * lapse_rate) / (STANDARD_GRAVITY * MOLAR_MASS_OF_AIR);
        pressure_altitude = (t0 / lapse_rate) * (1 - pow(ambient_pressure / QNH, exponent));
    }
    else
    {
        // base altitude
        double h0 = 11000;
        // base temperature at 11000m ISA
        double t0 = 216.650;
        // base pressure at 11000m ISA
        double p0 = 22699;

        pressure_altitude = h0 + (UNIVERSAL_GAS_CONSTANT * t0 / -STANDARD_GRAVITY / MOLAR_MASS_OF_AIR) * log(ambient_pressure / p0);
    }
    return pressure_altitude;
}

double get_sonic_speed(double SAT)
{
    /// ratio of specific heat
    const double gamma = 1.4;
    /// specific gas constant of air
    const double R = UNIVERSAL_GAS_CONSTANT / MOLAR_MASS_OF_AIR;
    return sqrt(gamma * R * SAT);
}

double get_static_temperature(double mach, double TAT) {
    return TAT / (1 + 0.2 * TAT_RECOVERY_FACTOR * pow(mach, 2));
}

/// https://web.archive.org/web/20110904190008if_/http://www.aviation.org.uk/pdf/Aircraft_Performance_Flight_Testing.pdf
double get_mach_number(double ambient_pressure, double total_pressure)
{
    /// qc = total - ambient
    double impact_pressure = total_pressure - ambient_pressure;
    double mach = sqrt((pow(((impact_pressure / ambient_pressure) + 1), 2.0 / 7.0) - 1) * 5);
    if (mach >= 1) {
        mach = solve_rayleigh_equation(ambient_pressure, total_pressure);
    }
    return mach;
}

double get_calibrated_airspeed(double ambient_pressure, double total_pressure)
{
    /// speed of sound at sea level.
    double a0 = get_sonic_speed(288.15);
    // Sea level pressure ISA.
    double p0 = 101325;
    double impact_pressure = total_pressure - ambient_pressure;
    double cas = sqrt((pow(((impact_pressure / p0) + 1), 2.0 / 7.0) - 1) * 5);

    if (cas > 1) {
        cas = solve_rayleigh_equation(p0, total_pressure);
    }
    cas = cas * a0;
    return cas;
}

double get_true_airspeed(double mach, double TAT) {
    double SAT = get_static_temperature(mach, TAT);
    double a = get_sonic_speed(SAT);
    double TAS = mach * a;
    return TAS;
}

double get_equivalent_airspeed(double mach, double ambient_pressure)
{
    //sonic speed at sea level ISA.
    double a0 = get_sonic_speed(288.15);
    //ambient pressure at sea level ISA.
    double p0 = 101325;
    double EAS = a0 * mach * sqrt(ambient_pressure / p0);
    return EAS;
}

/// <summary>
/// if get_mach_number get mach > 1. Rayleigh equation must be used for supersonic flow.
/// </summary>
/// <param name="ambient_pressure"></param>
/// <param name="total_pressure"></param>
/// <returns>mach number at supersonic</returns>
double solve_rayleigh_equation(double ambient_pressure, double total_pressure)
{
    const double b = 0.88128485;
    /// qc = total - ambient
    double impact_pressure = total_pressure - ambient_pressure;
    double a = ((impact_pressure / ambient_pressure) + 1);
    
    int iterations = 0;
    double mach = sqrt((pow(((impact_pressure / ambient_pressure) + 1), 2.0 / 7.0) - 1) * 5);
   // double b = (1 - (1 / (7 * pow(mach, 2))));
    while (iterations < RAYLEIGH_EQUATION_MAX_ITER) {
        double fx = b * sqrt((a) * pow(1 - 1 / (7 * pow(mach, 2)), 2.5)) - mach;
        double fxdx = (0.314745*a*(pow((1 - (1 / (7 * pow(mach, 2)))),1.5)))/(sqrt(a*pow((1 - (1 / (7 * pow(mach, 2)))),2.5))*pow(mach,3))-1;
        if (fabs(fx) < RAYLEIGH_EQUATION_TOL) {
            return mach;
        }
        mach = mach - fx / fxdx;
        iterations += 1;
    }
    return mach;
}

