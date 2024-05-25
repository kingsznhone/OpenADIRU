#include "vincenty.h"
#include "math.h"
#include "vincenty.h"
#include "converter.h"
#include "stdbool.h"

const double EPSILON16 = 2.220446049250313E-16;
//WGS84 ellipsiod
const double low_a = 6378137; //length of semi-major axis of the ellipsoid (radius at equator);
const double low_b = 6356752.3142; //length of semi-minor axis of the ellipsoid (radius at the poles);
const double f = 1.0 / 298.257223563; //flattening of the ellipsoid;
const int VINCENTY_MAXITERATIONS = 100;

double VincentyDirLat(double lat, double lon, double azimuth, double distance) {
    struct DirectParams p;
    p = VincentyDir(lat, lon, azimuth, distance);

    double x = p.sinU1 * p.sinSigma - p.cosU1 * p.cosSigma * p.cosAlpha1;
    double phi2 = atan2(p.sinU1 * p.cosSigma + p.cosU1 * p.sinSigma * p.cosAlpha1, (1.0 - f) * sqrt(pow(p.sinAlpha, 2) + pow(x, 2)));

    return ToDegrees(phi2);
}

double VincentyDirLon(double lat, double lon, double azimuth, double distance) {
    struct DirectParams p;
    p = VincentyDir(lat, lon, azimuth, distance);

    double lambda = atan2(p.sinSigma * p.sinAlpha1, p.cosU1 * p.cosSigma - p.sinU1 * p.sinSigma * p.cosAlpha1);
    double C = f / 16.0 * p.cosSqAlpha * (4.0 + f * (4.0 - 3.0 * p.cosSqAlpha));
    double fix1 = p.cos2sigmaM + C * p.cosSigma * (-1.0 + 2.0 * pow(p.cos2sigmaM, 2));
    double L = lambda - (1.0 - C) * f * p.sinAlpha * (p.sigma + C * p.sinSigma * fix1);

    double lambda2 = p.lambda1 + L;

    if (fabs(lambda2 - PI) < EPSILON16) {
        return 180.0;
    }
    else {
        return normalize_longitude(ToDegrees(lambda2));
    }
}

double VincentyDirRevAzimuth(double lat, double lon, double azimuth, double distance, bool returnAzimuth) {
    struct DirectParams p;
    p = VincentyDir(lat, lon, azimuth, distance);

    double x = p.sinU1 * p.sinSigma - p.cosU1 * p.cosSigma * p.cosAlpha1;
    double alpha2 = atan2(p.sinAlpha, -x);

    if (returnAzimuth) {
        return normalize_azimuth(ToDegrees(alpha2) + 180, true);
    }
    else {
        return normalize_azimuth(ToDegrees(alpha2), true);
    }
}

struct DirectParams VincentyDir(double lat, double lon, double azimuth, double distance)
{
    struct DirectParams p;

    const double phi1 = ToRadians(lat);
    p.lambda1 = ToRadians(lon);
    const double alpha1 = ToRadians(azimuth);
    const double s = distance;

    double fix1, fix2; // temp variables to prevent "formula too complex" errors

    p.sinAlpha1 = sin(alpha1);
    p.cosAlpha1 = cos(alpha1);

    double tanU1 = (1.0 - f) * tan(phi1);
    p.cosU1 = 1.0 / sqrt(1.0 + pow(tanU1, 2));
    p.sinU1 = tanU1 * p.cosU1;
    double sigma1 = atan2(tanU1, p.cosAlpha1); // sigma1 = angular distance on the sphere from the equator to P1
    p.sinAlpha = p.cosU1 * p.sinAlpha1; // Alpha = azimuth of the geodesic at the equator
    p.cosSqAlpha = 1.0 - pow(p.sinAlpha, 2);
    fix1 = pow(low_a, 2) - pow(low_b, 2);
    double uSq = p.cosSqAlpha * fix1 / pow(low_b, 2);
    fix1 = -768.0 + uSq * (320.0 - 175.0 * uSq);
    double A = 1 + uSq / 16384.0 * (4096.0 + uSq * fix1);
    fix1 = -128.0 + uSq * (74.0 - 47.0 * uSq);
    double B = uSq / 1024.0 * (256.0 + uSq * fix1);

    p.sigma = s / (low_b * A); // sigma = angular distance P1-P2 on the sphere
    double deltaSigma, sigma2;
    int iterationCount = 0;

    do {
        p.cos2sigmaM = cos(2.0 * sigma1 + p.sigma); // sigmaM = angular distance on the sphere from the equator to the midpoint of the line
        p.sinSigma = sin(p.sigma);
        p.cosSigma = cos(p.sigma);
        fix1 = (-1.0 + 2.0 * pow(p.cos2sigmaM, 2));
        fix2 = (-3.0 + 4.0 * pow(p.sinSigma, 2)) * (-3.0 + 4.0 * pow(p.cos2sigmaM, 2));
        deltaSigma = B * p.sinSigma * (p.cos2sigmaM + B / 4.0 * (p.cosSigma * fix1 - B / 6.0 * p.cos2sigmaM * fix2));
        sigma2 = p.sigma;
        p.sigma = s / (low_b * A) + deltaSigma;
        iterationCount++;
    } while (fabs(p.sigma - sigma2) > 1.0E-12 && iterationCount < VINCENTY_MAXITERATIONS); // iterate until negligible change in lambdaP (~0.006mm)

    if (iterationCount >= VINCENTY_MAXITERATIONS) {
        //ERR
    }

    return p;
}

double VincentyInvDistance(double lat1, double lon1, double lat2, double lon2) {
    InverseParams p;

    p = VincentyInv(lat1, lon1, lat2, lon2);

    if (fabs(p.s) < EPSILON16) {
        return 0;
    }
    else {
        return p.s;
    }
}

double VincentyInvFwdAzimuth(double lat1, double lon1, double lat2, double lon2) {
    InverseParams p = VincentyInv(lat1, lon1, lat2, lon2);

    if (fabs(p.s) < EPSILON16) {
        return 0.0;
    }

    double fwdAz;
    if (fabs(p.sinSqSigma) < EPSILON16) {
        fwdAz = 0.0;
    }
    else {
        fwdAz = atan2(p.cosU2 * p.sinLambda, p.cosU1 * p.sinU2 - p.sinU1 * p.cosU2 * p.cosLambda);
    }

    double normalized_fwd_azimuth = normalize_azimuth(ToDegrees(fwdAz), true);
    return normalized_fwd_azimuth;
}

double VincentyInvRevAzimuth(double lat1, double lon1, double lat2, double lon2, bool returnAzimuth) {
    InverseParams p = VincentyInv(lat1, lon1, lat2, lon2);

    if (fabs(p.s) < EPSILON16) {
        return 0.0;
    }

    double revAz;
    if (fabs(p.sinSqSigma) < EPSILON16) {
        revAz = PI;
    }
    else {
        revAz = atan2(p.cosU1 * p.sinLambda, -p.sinU1 * p.cosU2 + p.cosU1 * p.sinU2 * p.cosLambda);
    }

    double normalized_rev_azimuth;
    if (returnAzimuth) {
        normalized_rev_azimuth = normalize_azimuth(ToDegrees(revAz) + 180.0, true);
    }
    else {
        normalized_rev_azimuth = normalize_azimuth(ToDegrees(revAz), true);
    }
    return normalized_rev_azimuth;
}

struct InverseParams VincentyInv(double lat1, double lon1, double lat2, double lon2) {
    InverseParams p;
    double sinSigma;
    double cosSigma;
    double sinAlpha;
    double cosSqAlpha;
    double cos2sigmaM;
    double C;
    double uSq;
    double upper_B;
    double fix2, fix1; //temp variable to prevent "formula too complex.." error
    int iterationCount = 0;

    double iterationCheck;

    lat1 = ToRadians(lat1);
    lat2 = ToRadians(lat2);

    double L = ToRadians(lon2 - lon1);//L = difference in longitude, U = reduced latitude, defined by tan U=(1-f)*Tan(lat)

    double tanU1 = (1.0 - f) * tan(lat1);
    p.cosU1 = 1.0 / sqrt(1.0 + pow(tanU1, 2));
    p.sinU1 = tanU1 * p.cosU1;

    double tanU2 = (1.0 - f) * tan(lat2);
    p.cosU2 = 1.0 / sqrt(1.0 + pow(tanU2, 2));
    p.sinU2 = tanU2 * p.cosU2;

    bool antipodal = fabs(L) > PI / 2.0 || fabs(lat2 - lat1) > PI / 2;
    double lambda = L;//lambda = difference in longitude on an auxiliary sphere
    p.sigma = antipodal ? PI : 0;
    cosSigma = antipodal ? -1 : 1;
    cos2sigmaM = 1;//cos2sigmaM = angular distance on the sphere from the equator to the midpoint of the line
    cosSqAlpha = 1;//cosSqAlpha = azimuth of the geodesic at the equator
    double lambdaP;
    do {
        p.sinLambda = sin(lambda);
        p.cosLambda = cos(lambda);
        p.sinSqSigma = pow(p.cosU2 * p.sinLambda, 2) + pow(p.cosU1 * p.sinU2 - p.sinU1 * p.cosU2 * p.cosLambda, 2);

        if (fabs(p.sinSqSigma) < 1.0E-24) break; // co-incident/antipodal points

        sinSigma = sqrt(p.sinSqSigma);
        cosSigma = p.sinU1 * p.sinU2 + p.cosU1 * p.cosU2 * p.cosLambda;
        p.sigma = atan2(sinSigma, cosSigma);
        sinAlpha = p.cosU1 * p.cosU2 * p.sinLambda / sinSigma;
        cosSqAlpha = 1 - pow(sinAlpha, 2);

        if (cosSqAlpha != 0) {
            cos2sigmaM = cosSigma - 2 * p.sinU1 * p.sinU2 / cosSqAlpha;
        }
        else {
            cos2sigmaM = 0; // on equatorial line cosSqAlpha = 0 (par 6)
        }

        C = f / 16 * cosSqAlpha * (4 + f * (4 - 3 * cosSqAlpha));
        lambdaP = lambda;

        fix1 = cos2sigmaM + C * cosSigma * (-1 + 2 * pow(cos2sigmaM, 2));
        lambda = L + (1 - C) * f * sinAlpha * (p.sigma + C * sinSigma * fix1);

        iterationCheck = antipodal ? fabs(lambda) - PI : fabs(lambda);

        if (iterationCheck > PI) {
            // handle error: failed to converge
            break;
        }

        iterationCount++;
    } while (fabs(lambda - lambdaP) > 1.0E-12 && iterationCount < VINCENTY_MAXITERATIONS);//iterate until negligible change in lambdaP (~0.006mm)

    if (iterationCount >= VINCENTY_MAXITERATIONS) {
        // handle error: failed to converge
    }

    uSq = cosSqAlpha * (pow(low_a, 2) - pow(low_b, 2)) / pow(low_b, 2);

    fix1 = -768 + uSq * (320 - 175 * uSq);
    p.upper_A = 1 + uSq / 16384 * (4096 + uSq * fix1);

    fix1 = -128 + uSq * (74 - 47 * uSq);
    upper_B = uSq / 1024 * (256 + uSq * fix1);

    fix1 = cosSigma * (-1 + 2 * pow(cos2sigmaM, 2));
    fix2 = upper_B / 6 * cos2sigmaM * (-3 + 4 * pow(sinSigma, 2)) * (-3 + 4 * pow(cos2sigmaM, 2));

    p.deltaSigma = upper_B * sinSigma * (cos2sigmaM + upper_B / 4 * (fix1 - fix2));
    p.s = low_b * p.upper_A * (p.sigma - p.deltaSigma); //s = length of the geodesic

    return p;
}

double modulo_double(double dividend, double divisor, bool sameSignAsDivisor) {
    // http://en.wikipedia.org/wiki/Modulo_operation
    double result;
    if (sameSignAsDivisor) {
        result = dividend - (divisor * floor(dividend / divisor));
    }
    else {
        result = dividend - (divisor * trunc(dividend / divisor));
    }

    // this function can only be accurate when (a / b) is outside [-2.22E-16,+2.22E-16]
    // without this correction, ModDouble(.66, .06) = 5.55111512312578E-17 when it should be 0
    // http://en.wikipedia.org/wiki/Machine_epsilon
    // Correct for floating-point precision errors
    if (fabs(result) <= EPSILON16) {
        result = 0;
    }
    return result;
}

int get_sign(double val) {
    return (val >= 0) ? 1 : -1;
}

double normalize_latitude(double lat) {
    return (fabs(fmod(lat - 90, 360)) - 180) * ((lat > 90) ? 1 : -1);
}

// Normalizes longitude to -180..+180 range
double normalize_longitude(double lon) {
    return 2 * (fmod((lon / 2) + 90, 180) - 90);
}

// Normalizes azimuth to 0..360 range. Note: by default input and return values have the same sign. To obtain only positive values pass positiveOnly = true
double normalize_azimuth(double azimuth, bool positiveOnly) {
    double result = fmod(azimuth, 360);
    if (positiveOnly && result < 0) {
        result += 360;
    }
    return result;
}