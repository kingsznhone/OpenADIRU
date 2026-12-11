#include "openadiru/converter.h"
#include <math.h>

const char *openadiru_version_string(void) {
    return OPENADIRU_VERSION_STRING;
}

double mps_to_knots(double mps) {
    return mps * 1.9438444924;
}

double knots_to_mps(double knots) {
    return knots * 0.5144444444;
}

double kph_to_knots(double kph) {
    return kph * 0.539957;
}

double knots_to_kph(double knots) {
    return knots * 1.852;
}

double feet_to_meter(double feet) {
    return 0.3048 * feet;
}

double meter_to_feet(double meter) {
    return meter * 3.28084;
}

double inHg_to_hPa(double inHg, double OAT) {
    double conversion_factor = -0.610897436 * OAT + 3386.38;
    double pascal = conversion_factor * inHg;
    return pascal / 100.0;
}

double hPa_to_inHg(double hPa, double OAT) {
    double conversion_factor = -0.610897436 * OAT + 3386.38;
    return hPa * 100.0 / conversion_factor;
}

double ToRadians(double degrees) {
    return degrees * (OPENADIRU_PI / 180.0);
}

double ToDegrees(double radians) {
    return (radians * 180.0) / OPENADIRU_PI;
}
