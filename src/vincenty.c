#include "openadiru/vincenty.h"
#include "openadiru/converter.h"
#include <math.h>

static constexpr double EPSILON16 = 2.220446049250313E-16;
static constexpr double WGS84_A   = 6'378'137.0;
static constexpr double WGS84_B   = 6'356'752.314245;
static constexpr double WGS84_F   = 1.0 / 298.257223563;
static constexpr int VINCENTY_MAXITERATIONS = 100;

double VincentyDirLat(double lat, double lon, double azimuth, double distance) {
    struct DirectParams p = VincentyDir(lat, lon, azimuth, distance);
    double x = p.sinU1 * p.sinSigma - p.cosU1 * p.cosSigma * p.cosAlpha1;
    double phi2 = atan2(p.sinU1 * p.cosSigma + p.cosU1 * p.sinSigma * p.cosAlpha1,
                        (1.0 - WGS84_F) * sqrt(p.sinAlpha * p.sinAlpha + x * x));
    return ToDegrees(phi2);
}

double VincentyDirLon(double lat, double lon, double azimuth, double distance) {
    struct DirectParams p = VincentyDir(lat, lon, azimuth, distance);
    double lambda = atan2(p.sinSigma * p.sinAlpha1,
                          p.cosU1 * p.cosSigma - p.sinU1 * p.sinSigma * p.cosAlpha1);
    double C = WGS84_F / 16.0 * p.cosSqAlpha * (4.0 + WGS84_F * (4.0 - 3.0 * p.cosSqAlpha));
    double fix1 = p.cos2sigmaM + C * p.cosSigma * (-1.0 + 2.0 * p.cos2sigmaM * p.cos2sigmaM);
    double L = lambda - (1.0 - C) * WGS84_F * p.sinAlpha * (p.sigma + C * p.sinSigma * fix1);
    double lambda2 = p.lambda1 + L;

    if (fabs(lambda2 - OPENADIRU_PI) < EPSILON16) {
        return 180.0;
    }
    return normalize_longitude(ToDegrees(lambda2));
}

double VincentyDirRevAzimuth(double lat, double lon, double azimuth, double distance, bool returnAzimuth) {
    struct DirectParams p = VincentyDir(lat, lon, azimuth, distance);
    double x = p.sinU1 * p.sinSigma - p.cosU1 * p.cosSigma * p.cosAlpha1;
    double alpha2 = atan2(p.sinAlpha, -x);
    if (returnAzimuth) {
        return normalize_azimuth(ToDegrees(alpha2) + 180.0, true);
    }
    return normalize_azimuth(ToDegrees(alpha2), true);
}

struct DirectParams VincentyDir(double lat, double lon, double azimuth, double distance) {
    struct DirectParams p = {};

    const double phi1 = ToRadians(lat);
    p.lambda1 = ToRadians(lon);
    const double alpha1 = ToRadians(azimuth);
    const double s = distance;

    p.sinAlpha1 = sin(alpha1);
    p.cosAlpha1 = cos(alpha1);

    double tanU1 = (1.0 - WGS84_F) * tan(phi1);
    p.cosU1 = 1.0 / sqrt(1.0 + tanU1 * tanU1);
    p.sinU1 = tanU1 * p.cosU1;
    double sigma1 = atan2(tanU1, p.cosAlpha1);
    p.sinAlpha = p.cosU1 * p.sinAlpha1;
    p.cosSqAlpha = 1.0 - p.sinAlpha * p.sinAlpha;

    double uSq = p.cosSqAlpha * (WGS84_A * WGS84_A - WGS84_B * WGS84_B) / (WGS84_B * WGS84_B);
    double A = 1.0 + uSq / 16384.0 * (4096.0 + uSq * (-768.0 + uSq * (320.0 - 175.0 * uSq)));
    double B = uSq / 1024.0 * (256.0 + uSq * (-128.0 + uSq * (74.0 - 47.0 * uSq)));

    p.sigma = s / (WGS84_B * A);
    double deltaSigma = 0.0;
    double sigma2 = 0.0;
    int iterationCount = 0;

    do {
        p.cos2sigmaM = cos(2.0 * sigma1 + p.sigma);
        p.sinSigma = sin(p.sigma);
        p.cosSigma = cos(p.sigma);
        double cos2m2 = p.cos2sigmaM * p.cos2sigmaM;
        double fix1 = -1.0 + 2.0 * cos2m2;
        double fix2 = (-3.0 + 4.0 * p.sinSigma * p.sinSigma) * (-3.0 + 4.0 * cos2m2);
        deltaSigma = B * p.sinSigma *
                     (p.cos2sigmaM + B / 4.0 * (p.cosSigma * fix1 - B / 6.0 * p.cos2sigmaM * fix2));
        sigma2 = p.sigma;
        p.sigma = s / (WGS84_B * A) + deltaSigma;
        iterationCount++;
    } while (fabs(p.sigma - sigma2) > 1.0E-12 && iterationCount < VINCENTY_MAXITERATIONS);

    return p;
}

double VincentyInvDistance(double lat1, double lon1, double lat2, double lon2) {
    struct InverseParams p = VincentyInv(lat1, lon1, lat2, lon2);
    if (fabs(p.s) < EPSILON16) {
        return 0.0;
    }
    return p.s;
}

double VincentyInvFwdAzimuth(double lat1, double lon1, double lat2, double lon2) {
    struct InverseParams p = VincentyInv(lat1, lon1, lat2, lon2);
    if (fabs(p.s) < EPSILON16) {
        return 0.0;
    }
    double fwdAz = 0.0;
    if (fabs(p.sinSqSigma) >= EPSILON16) {
        fwdAz = atan2(p.cosU2 * p.sinLambda, p.cosU1 * p.sinU2 - p.sinU1 * p.cosU2 * p.cosLambda);
    }
    return normalize_azimuth(ToDegrees(fwdAz), true);
}

double VincentyInvRevAzimuth(double lat1, double lon1, double lat2, double lon2, bool returnAzimuth) {
    struct InverseParams p = VincentyInv(lat1, lon1, lat2, lon2);
    if (fabs(p.s) < EPSILON16) {
        return 0.0;
    }
    double revAz = OPENADIRU_PI;
    if (fabs(p.sinSqSigma) >= EPSILON16) {
        revAz = atan2(p.cosU1 * p.sinLambda, -p.sinU1 * p.cosU2 + p.cosU1 * p.sinU2 * p.cosLambda);
    }
    if (returnAzimuth) {
        return normalize_azimuth(ToDegrees(revAz) + 180.0, true);
    }
    return normalize_azimuth(ToDegrees(revAz), true);
}

struct InverseParams VincentyInv(double lat1, double lon1, double lat2, double lon2) {
    struct InverseParams p = {};
    double sinSigma = 0.0;
    double cosSigma = 0.0;
    double sinAlpha = 0.0;
    double cosSqAlpha = 1.0;
    double cos2sigmaM = 1.0;
    int iterationCount = 0;

    lat1 = ToRadians(lat1);
    lat2 = ToRadians(lat2);
    double L = ToRadians(lon2 - lon1);

    double tanU1 = (1.0 - WGS84_F) * tan(lat1);
    p.cosU1 = 1.0 / sqrt(1.0 + tanU1 * tanU1);
    p.sinU1 = tanU1 * p.cosU1;

    double tanU2 = (1.0 - WGS84_F) * tan(lat2);
    p.cosU2 = 1.0 / sqrt(1.0 + tanU2 * tanU2);
    p.sinU2 = tanU2 * p.cosU2;

    bool antipodal = fabs(L) > OPENADIRU_PI / 2.0 || fabs(lat2 - lat1) > OPENADIRU_PI / 2.0;
    double lambda = L;
    p.sigma = antipodal ? OPENADIRU_PI : 0.0;
    cosSigma = antipodal ? -1.0 : 1.0;
    double lambdaP = 0.0;

    do {
        p.sinLambda = sin(lambda);
        p.cosLambda = cos(lambda);
        double t1 = p.cosU2 * p.sinLambda;
        double t2 = p.cosU1 * p.sinU2 - p.sinU1 * p.cosU2 * p.cosLambda;
        p.sinSqSigma = t1 * t1 + t2 * t2;

        if (fabs(p.sinSqSigma) < 1.0E-24) {
            break;
        }

        sinSigma = sqrt(p.sinSqSigma);
        cosSigma = p.sinU1 * p.sinU2 + p.cosU1 * p.cosU2 * p.cosLambda;
        p.sigma = atan2(sinSigma, cosSigma);
        sinAlpha = p.cosU1 * p.cosU2 * p.sinLambda / sinSigma;
        cosSqAlpha = 1.0 - sinAlpha * sinAlpha;

        if (cosSqAlpha != 0.0) {
            cos2sigmaM = cosSigma - 2.0 * p.sinU1 * p.sinU2 / cosSqAlpha;
        } else {
            cos2sigmaM = 0.0;
        }

        double C = WGS84_F / 16.0 * cosSqAlpha * (4.0 + WGS84_F * (4.0 - 3.0 * cosSqAlpha));
        lambdaP = lambda;
        double fix1 = cos2sigmaM + C * cosSigma * (-1.0 + 2.0 * cos2sigmaM * cos2sigmaM);
        lambda = L + (1.0 - C) * WGS84_F * sinAlpha * (p.sigma + C * sinSigma * fix1);

        double iterationCheck = antipodal ? fabs(lambda) - OPENADIRU_PI : fabs(lambda);
        if (iterationCheck > OPENADIRU_PI) {
            break;
        }
        iterationCount++;
    } while (fabs(lambda - lambdaP) > 1.0E-12 && iterationCount < VINCENTY_MAXITERATIONS);

    double uSq = cosSqAlpha * (WGS84_A * WGS84_A - WGS84_B * WGS84_B) / (WGS84_B * WGS84_B);
    p.upper_A = 1.0 + uSq / 16384.0 * (4096.0 + uSq * (-768.0 + uSq * (320.0 - 175.0 * uSq)));
    double upper_B = uSq / 1024.0 * (256.0 + uSq * (-128.0 + uSq * (74.0 - 47.0 * uSq)));

    double fix1 = cosSigma * (-1.0 + 2.0 * cos2sigmaM * cos2sigmaM);
    double fix2 = upper_B / 6.0 * cos2sigmaM * (-3.0 + 4.0 * sinSigma * sinSigma) *
                  (-3.0 + 4.0 * cos2sigmaM * cos2sigmaM);
    p.deltaSigma = upper_B * sinSigma * (cos2sigmaM + upper_B / 4.0 * (fix1 - fix2));
    p.s = WGS84_B * p.upper_A * (p.sigma - p.deltaSigma);

    return p;
}

double modulo_double(double dividend, double divisor, bool sameSignAsDivisor) {
    double result = sameSignAsDivisor ? (dividend - (divisor * floor(dividend / divisor)))
                                      : (dividend - (divisor * trunc(dividend / divisor)));
    if (fabs(result) <= EPSILON16) {
        result = 0.0;
    }
    return result;
}

int get_sign(double val) {
    return (val >= 0.0) ? 1 : -1;
}

double normalize_latitude(double lat) {
    return (fabs(fmod(lat - 90.0, 360.0)) - 180.0) * ((lat > 90.0) ? 1.0 : -1.0);
}

double normalize_longitude(double lon) {
    return 2.0 * (fmod((lon / 2.0) + 90.0, 180.0) - 90.0);
}

double normalize_azimuth(double azimuth, bool positiveOnly) {
    double result = fmod(azimuth, 360.0);
    if (positiveOnly && result < 0.0) {
        result += 360.0;
    }
    return result;
}
