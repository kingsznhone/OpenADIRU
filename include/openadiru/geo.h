//===-- openadiru/geo.h - WGS-84 & 3D attitude math utilities ---*- C23 -*-===//
//
// Part of the OpenADIRU Project, under the GPLv3
// See https://www.gnu.org/licenses/gpl-3.0.en.html#license-text for license information.
//
//===----------------------------------------------------------------------===//

#ifndef OPENADIRU_GEO_H
#define OPENADIRU_GEO_H

#include "openadiru/export.h"

#define OPENADIRU_WGS84_A       6'378'137.0
#define OPENADIRU_WGS84_F       (1.0 / 298.257223563)
#define OPENADIRU_WGS84_OMEGA_E 7.292115e-5

#ifdef __cplusplus
extern "C" {
#endif

OPENADIRU_API void geo_wgs84_radii(double lat_rad, double *rm_m, double *rn_m);
[[nodiscard]] OPENADIRU_API double geo_wgs84_gravity(double lat_rad, double alt_m);

[[nodiscard]] OPENADIRU_API double geo_wrap_deg_360(double deg);
[[nodiscard]] OPENADIRU_API double geo_wrap_rad_pi(double rad);
[[nodiscard]] OPENADIRU_API double geo_wrap_rad_2pi(double rad);

OPENADIRU_API void geo_quat_normalize(double q[4]);
OPENADIRU_API void geo_quat_mul(const double a[4], const double b[4], double out[4]);
OPENADIRU_API void geo_quat_from_rotvec(const double phi_rad[3], double dq[4]);
OPENADIRU_API void geo_euler_to_quat(double roll_rad, double pitch_rad, double yaw_rad, double q_bn[4]);
OPENADIRU_API void geo_quat_to_euler(const double q_bn[4], double *roll_rad, double *pitch_rad, double *yaw_rad);
OPENADIRU_API void geo_quat_to_dcm(const double q_bn[4], double C_bn[3][3]);

#ifdef __cplusplus
}
#endif

#endif /* OPENADIRU_GEO_H */
