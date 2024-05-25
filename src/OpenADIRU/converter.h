#pragma once
const double PI = 3.14159265358979;

extern "C" {
    /// <summary>
    /// Convert meter per second to knot.
    /// </summary>
    /// <param name="ms"> meter per second</param>
    /// <returns>knot</returns>
    double mps_to_knots(double ms);

    /// <summary>
    /// Convert knot to meter per second.
    /// </summary>
    /// <param name="knot"></param>
    /// <returns>m/s</returns>
    double knots_to_mps(double knot);

    /// <summary>
    /// Convert kilometer per hour to knots
    /// </summary>
    /// <param name="kph"></param>
    /// <returns></returns>
    double kph_to_knots(double kph);

    /// <summary>
    /// Convert knots to kilometer per hour
    /// </summary>
    /// <param name="knot"></param>
    /// <returns></returns>
    double knots_to_kph(double knot);

    /// <summary>
    /// Convert Feet to Meter
    /// </summary>
    /// <param name="feet"></param>
    /// <returns>meter</returns>
    double feet_to_meter(double feet);

    /// <summary>
    /// Convert Meter to Feet
    /// </summary>
    /// <param name="meter"></param>
    /// <returns>feet</returns>
    double meter_to_feet(double meter);

    /// <summary>
    /// Convert Altimeter setting(inHg) to QNH(hPa).
    /// </summary>
    /// <param name="inHg">Inch of mercury</param>
    /// <param name="OAT">Degree Celsius</param>
    /// <returns>hPa</returns>
    double inHg_to_hPa(double inHg, double OAT);

    /// <summary>
    /// Convert QNH(hPa) to Altimeter setting(inHg)
    /// </summary>
    /// <param name="hPa"></param>
    /// <param name="OAT">Degree Celsius</param>
    /// <returns>inHg</returns>
    double hPa_to_inHg(double hPa, double OAT);

    /// <summary>
    /// Convert degree to radian
    /// </summary>
    /// <param name="degrees"></param>
    /// <returns></returns>
    double ToRadians(double degrees);

    /// <summary>
    /// Convert radian to degree
    /// </summary>
    /// <param name="radians"></param>
    /// <returns></returns>
    double ToDegrees(double radians);
}
