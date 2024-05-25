///===-- OpenADIRU/vincenty.h - Vincenty's Formulae definition -------*-  C17 -*-===//
///
/// Part of the OpenADIRU Project, under the GPLv3
/// See https://www.gnu.org/licenses/gpl-3.0.en.html#license-text for license information.
///
///===--------------------------------------------------------------------------===//
///
/// This file contains the declaration of the Vincenty's Formulae.
/// Direct solution given Lon/Lat, distance, azimuth
/// Return destination Lon/Lat, Azimuth.
/// Inverse solution given 2 coordinate
/// Return distance and azimuth
/// Reference: https://github.com/tdjastrzebski/Vincenty-Excel
///
///===--------------------------------------------------------------------------===//

#pragma once

#include "math.h"
#include "stdbool.h"

struct DirectParams {
    double sinU1;
    double cosU1;
    double sigma;
    double sinSigma;
    double cosSigma;
    double cosAlpha1;
    double cosSqAlpha;
    double cos2sigmaM;
    double sinAlpha;
    double sinAlpha1;
    double lambda1;
};

struct InverseParams {
    double upper_A;
    double sigma;
    double sinSqSigma;
    double deltaSigma;
    double sinU1;
    double cosU1;
    double sinU2;
    double cosU2;
    double cosLambda;
    double sinLambda;
    double s;
};

extern "C" {
    /// <summary>
    /// Calculates geodesic latitude (in degrees) based on one point, bearing (in degrees) and distance (in m)
    /// using Vincenty's direct formula for ellipsoids
    /// </summary>
    /// <param name="lat"></param>
    /// <param name="lon"></param>
    /// <param name="azimuth"></param>
    /// <param name="distance"></param>
    /// <returns></returns>
    double VincentyDirLat(double lat, double lon, double azimuth, double distance);

    /// <summary>
    ///  Calculates geodesic longitude (in degrees) based on one point, bearing (in degrees) and distance (in m)
    /// using Vincenty's direct formula for ellipsoids.
    /// </summary>
    /// <param name="lat"></param>
    /// <param name="lon"></param>
    /// <param name="azimuth"></param>
    /// <param name="distance"></param>
    /// <returns></returns>
    double VincentyDirLon(double lat, double lon, double azimuth, double distance);

    /// <summary>
    /// Calculates geodesic reverse azimuth (in degrees) based on one point, bearing (in degrees) and distance (in m)
    /// using Vincenty's direct formula for ellipsoids.
    /// </summary>
    /// <param name="lat"></param>
    /// <param name="lon"></param>
    /// <param name="azimuth"></param>
    /// <param name="distance"></param>
    /// <param name="returnAzimuth"></param>
    /// <returns></returns>
    double VincentyDirRevAzimuth(double lat, double lon, double azimuth, double distance, bool returnAzimuth);

    struct DirectParams VincentyDir(double lat, double lon, double azimuth, double distance);

    /// <summary>
    /// Calculates geodesic distance (in m) between two points specified by latitude/longitude (in numeric degrees)
    /// using Vincenty's inverse formula for ellipsoids.
    /// </summary>
    /// <param name="lat1"></param>
    /// <param name="lon1"></param>
    /// <param name="lat2"></param>
    /// <param name="lon2"></param>
    /// <returns></returns>
    double VincentyInvDistance(double lat1, double lon1, double lat2, double lon2);

    /// <summary>
    /// Calculates geodesic azimuth (in degrees) between two points specified by latitude/longitude (in numeric degrees)
    /// using Vincenty's inverse formula for ellipsoids.
    /// </summary>
    /// <param name="lat1"></param>
    /// <param name="lon1"></param>
    /// <param name="lat2"></param>
    /// <param name="lon2"></param>
    /// <returns></returns>
    double VincentyInvFwdAzimuth(double lat1, double lon1, double lat2, double lon2);

    /// <summary>
    /// Calculates geodesic reverse azimuth (in degrees) between two points specified by latitude/longitude (in numeric degrees)
    /// using Vincenty's inverse formula for ellipsoids.
    /// </summary>
    /// <param name="lat1"></param>
    /// <param name="lon1"></param>
    /// <param name="lat2"></param>
    /// <param name="lon2"></param>
    /// <param name="returnAzimuth"></param>
    /// <returns></returns>
    double VincentyInvRevAzimuth(double lat1, double lon1, double lat2, double lon2, bool returnAzimuth);

    struct InverseParams VincentyInv(double lat1, double lon1, double lat2, double lon2);

    double modulo_double(double dividend, double divisor, bool sameSignAsDivisor);

    /// <summary>
    /// Get Sign of value;
    /// </summary>
    /// <param name="val"></param>
    /// <returns></returns>
    int get_sign(double val);

    /// <summary>
    /// Normalizes latitude to -90..+90 range
    /// </summary>
    /// <param name="lat"></param>
    /// <returns></returns>
    double normalize_latitude(double lat);

    /// <summary>
    /// Normalizes longitude to -180..+180 range
    /// </summary>
    /// <param name="lon"></param>
    /// <returns></returns>
    double normalize_longitude(double lon);

    /// <summary>
    /// Normalizes azimuth to 0..360 range. Note: by default input and return values have the same sign. To obtain only positive values pass positiveOnly = true
    /// </summary>
    /// <param name="azimuth"></param>
    /// <param name="positiveOnly"></param>
    /// <returns></returns>
    double normalize_azimuth(double azimuth, bool positiveOnly);
}