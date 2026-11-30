//===-- openadiru/vincenty.h - Vincenty's Formulae definition ---*- C23 -*-===//
//
// Part of the OpenADIRU Project, under the GPLv3
// See https://www.gnu.org/licenses/gpl-3.0.en.html#license-text for license information.
//
//===----------------------------------------------------------------------===//

#ifndef OPENADIRU_VINCENTY_H
#define OPENADIRU_VINCENTY_H

#include "openadiru/export.h"
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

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

[[nodiscard]] OPENADIRU_API double VincentyDirLat(double lat, double lon, double azimuth, double distance);
[[nodiscard]] OPENADIRU_API double VincentyDirLon(double lat, double lon, double azimuth, double distance);
[[nodiscard]] OPENADIRU_API double VincentyDirRevAzimuth(double lat, double lon, double azimuth, double distance, bool returnAzimuth);
[[nodiscard]] OPENADIRU_API struct DirectParams VincentyDir(double lat, double lon, double azimuth, double distance);

[[nodiscard]] OPENADIRU_API double VincentyInvDistance(double lat1, double lon1, double lat2, double lon2);
[[nodiscard]] OPENADIRU_API double VincentyInvFwdAzimuth(double lat1, double lon1, double lat2, double lon2);
[[nodiscard]] OPENADIRU_API double VincentyInvRevAzimuth(double lat1, double lon1, double lat2, double lon2, bool returnAzimuth);
[[nodiscard]] OPENADIRU_API struct InverseParams VincentyInv(double lat1, double lon1, double lat2, double lon2);

[[nodiscard]] OPENADIRU_API double modulo_double(double dividend, double divisor, bool sameSignAsDivisor);
[[nodiscard]] OPENADIRU_API int    get_sign(double val);
[[nodiscard]] OPENADIRU_API double normalize_latitude(double lat);
[[nodiscard]] OPENADIRU_API double normalize_longitude(double lon);
[[nodiscard]] OPENADIRU_API double normalize_azimuth(double azimuth, bool positiveOnly);

#ifdef __cplusplus
}
#endif

#endif /* OPENADIRU_VINCENTY_H */
