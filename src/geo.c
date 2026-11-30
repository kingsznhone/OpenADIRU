//===-- src/geo.c - WGS-84 & 3D attitude math implementation ----*- C17 -*-===//
//
// Part of the OpenADIRU Project, under the GPLv3
// See https://www.gnu.org/licenses/gpl-3.0.en.html#license-text for license information.
//
//===----------------------------------------------------------------------===//

#include "openadiru/geo.h"
#include "openadiru/converter.h"
#include <math.h>

static const double WGS84_E2     = OPENADIRU_WGS84_F * (2.0 - OPENADIRU_WGS84_F);
static const double WGS84_M_GRAV = 0.00344978650684;

static double clamp_unit(double x) {
    if (x < -1.0) return -1.0;
    if (x >  1.0) return  1.0;
    return x;
}

double geo_wrap_deg_360(double deg) {
    double r = fmod(deg, 360.0);
    if (r < 0.0) r += 360.0;
    if (r >= 360.0) r -= 360.0;
    return r;
}

double geo_wrap_rad_pi(double rad) {
    double r = fmod(rad + OPENADIRU_PI, 2.0 * OPENADIRU_PI);
    if (r < 0.0) r += 2.0 * OPENADIRU_PI;
    return r - OPENADIRU_PI;
}

double geo_wrap_rad_2pi(double rad) {
    double r = fmod(rad, 2.0 * OPENADIRU_PI);
    if (r < 0.0) r += 2.0 * OPENADIRU_PI;
    return r;
}

void geo_wgs84_radii(double lat_rad, double *rm_m, double *rn_m) {
    double s = sin(lat_rad);
    double denom = 1.0 - WGS84_E2 * s * s;
    double sqrt_d = sqrt(denom);
    if (rm_m) *rm_m = OPENADIRU_WGS84_A * (1.0 - WGS84_E2) / (denom * sqrt_d);
    if (rn_m) *rn_m = OPENADIRU_WGS84_A / sqrt_d;
}

double geo_wgs84_gravity(double lat_rad, double alt_m) {
    double s = sin(lat_rad);
    double s2 = s * s;
    double g0 = 9.7803253359 * (1.0 + 0.00193185265241 * s2) / sqrt(1.0 - WGS84_E2 * s2);
    double h_a = alt_m / OPENADIRU_WGS84_A;
    return g0 * (1.0 - 2.0 * (1.0 + OPENADIRU_WGS84_F + WGS84_M_GRAV - 2.0 * OPENADIRU_WGS84_F * s2) * h_a +
                 3.0 * h_a * h_a);
}

void geo_quat_normalize(double q[4]) {
    double n = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (n < 1.0e-15) {
        q[0] = 1.0;
        q[1] = 0.0;
        q[2] = 0.0;
        q[3] = 0.0;
        return;
    }
    double inv = 1.0 / n;
    if (q[0] < 0.0) inv = -inv; /* Canonical hemisphere w >= 0 */
    q[0] *= inv;
    q[1] *= inv;
    q[2] *= inv;
    q[3] *= inv;
}

void geo_quat_mul(const double a[4], const double b[4], double out[4]) {
    double w = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
    double x = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
    double y = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
    double z = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
    out[0] = w;
    out[1] = x;
    out[2] = y;
    out[3] = z;
}

void geo_quat_from_rotvec(const double phi_rad[3], double dq[4]) {
    double angle = sqrt(phi_rad[0] * phi_rad[0] + phi_rad[1] * phi_rad[1] + phi_rad[2] * phi_rad[2]);
    if (angle < 1.0e-8) {
        double a2 = angle * angle;
        dq[0] = 1.0 - a2 / 8.0;
        double scale = 0.5 - a2 / 48.0;
        dq[1] = phi_rad[0] * scale;
        dq[2] = phi_rad[1] * scale;
        dq[3] = phi_rad[2] * scale;
    } else {
        double half = 0.5 * angle;
        double s = sin(half) / angle;
        dq[0] = cos(half);
        dq[1] = phi_rad[0] * s;
        dq[2] = phi_rad[1] * s;
        dq[3] = phi_rad[2] * s;
    }
}

void geo_euler_to_quat(double roll_rad, double pitch_rad, double yaw_rad, double q_bn[4]) {
    double cr = cos(0.5 * roll_rad);
    double sr = sin(0.5 * roll_rad);
    double cp = cos(0.5 * pitch_rad);
    double sp = sin(0.5 * pitch_rad);
    double cy = cos(0.5 * yaw_rad);
    double sy = sin(0.5 * yaw_rad);

    q_bn[0] = cr * cp * cy + sr * sp * sy;
    q_bn[1] = sr * cp * cy - cr * sp * sy;
    q_bn[2] = cr * sp * cy + sr * cp * sy;
    q_bn[3] = cr * cp * sy - sr * sp * cy;
    geo_quat_normalize(q_bn);
}

void geo_quat_to_dcm(const double q_bn[4], double C_bn[3][3]) {
    double w = q_bn[0], x = q_bn[1], y = q_bn[2], z = q_bn[3];
    double xx = x * x, yy = y * y, zz = z * z;
    double xy = x * y, xz = x * z, yz = y * z;
    double wx = w * x, wy = w * y, wz = w * z;

    C_bn[0][0] = 1.0 - 2.0 * (yy + zz);
    C_bn[0][1] = 2.0 * (xy - wz);
    C_bn[0][2] = 2.0 * (xz + wy);

    C_bn[1][0] = 2.0 * (xy + wz);
    C_bn[1][1] = 1.0 - 2.0 * (xx + zz);
    C_bn[1][2] = 2.0 * (yz - wx);

    C_bn[2][0] = 2.0 * (xz - wy);
    C_bn[2][1] = 2.0 * (yz + wx);
    C_bn[2][2] = 1.0 - 2.0 * (xx + yy);
}

void geo_quat_to_euler(const double q_bn[4], double *roll_rad, double *pitch_rad, double *yaw_rad) {
    double C[3][3];
    geo_quat_to_dcm(q_bn, C);

    double pitch = asin(clamp_unit(-C[2][0]));
    double roll  = atan2(C[2][1], C[2][2]);
    double yaw   = geo_wrap_rad_2pi(atan2(C[1][0], C[0][0]));

    if (roll_rad)  *roll_rad  = roll;
    if (pitch_rad) *pitch_rad = pitch;
    if (yaw_rad)   *yaw_rad   = yaw;
}
