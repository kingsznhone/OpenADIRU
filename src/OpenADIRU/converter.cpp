#include "converter.h"
#include "math.h"

double mps_to_knots(double mps)
{
    return mps * 1.9438444924;
}

double knots_to_mps(double knots)
{
    return knots * 0.5144444444;
}

double kph_to_knots(double kph)
{
    return kph * 0.539957;
}

double knots_to_kph(double knots)
{
    return knots * 1.852;
}

double feet_to_meter(double feet) {
    return 0.3048 * feet;
}

double meter_to_feet(double meter)
{
    return  meter * 3.28084;
}

double inHg_to_hPa(double inHg, double OAT)
{
    ///Conversion factor at 0℃ = 3386.38;
    ///Conversion factor at 15.6℃ = 3376.85;
    ///With Slope-Intercept Form of a Straight Line
    ///cf = mt+B
    ///cf = Conversion factor
    ///m = −0.610897436
    ///t = temperature in Celsius
    ///b = 3386.38
    double convertion_factor = -0.610897436 * OAT + 3386.38;
    double pascal = 3386.3753 * inHg;
    return pascal / 100;
}

double hPa_to_inHg(double hPa, double OAT)
{
    double convertion_factor = -0.610897436 * OAT + 3386.38;
    double inHg = hPa * 100 / convertion_factor;
    return inHg;
}

double ToRadians(double degrees) {
    return degrees * (PI / 180);
}

double ToDegrees(double radians) {
    return (radians * 180) / PI;
}