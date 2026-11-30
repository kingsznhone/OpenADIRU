//===-- openadiru/iru.h - Inertial Reference Unit (15-state ESKF) -*- C17 -*-===//
//
// Part of the OpenADIRU Project, under the GPLv3
// See https://www.gnu.org/licenses/gpl-3.0.en.html#license-text for license information.
//
//===----------------------------------------------------------------------===//
///
/// Hardware-agnostic Strapdown Inertial Reference Unit (IRU) fused with GNSS
/// via a 15-state Error-State Kalman Filter (ESKF).
///
/// Coordinate & Sign Conventions:
///   - Navigation frame (n): Local NED (X = North, Y = East, Z = Down)
///   - Body frame (b):       Aircraft FRD (X = Forward, Y = Right wing, Z = Down)
///   - Quaternion q_bn:      Scalar-first Hamilton [w, x, y, z], body -> nav
///   - Euler (Z-Y-X):        Yaw [0,360) CW from True North, Pitch nose UP +, Roll right wing DOWN +
///   - Accelerometer:        Specific force f_b = a_b - g_b in FRD (m/s^2)
///   - Gyroscope:            Inertial rate omega_ib^b in FRD (rad/s) or delta angle (rad)
///
//===----------------------------------------------------------------------===//

#ifndef OPENADIRU_IRU_H
#define OPENADIRU_IRU_H

#include "openadiru/export.h"
#include "openadiru/geo.h"
#include "openadiru/wmm.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define IRU_ESKF_DIM 15

typedef enum IRU_Error {
    IRU_OK = 0,
    IRU_ERR_NULL_ARG = -1,
    IRU_ERR_NOT_INITIALIZED = -2,
    IRU_ERR_INVALID_DT = -3,
    IRU_ERR_INVALID_DATA = -4,
    IRU_ERR_OUTLIER_REJECTED = -5
} IRU_Error;

typedef enum IRU_Status {
    IRU_STATUS_UNINITIALIZED = 0,
    IRU_STATUS_NAV = 1,
    IRU_STATUS_DEAD_RECKONING = 2,
    IRU_STATUS_FAULT = 3
} IRU_Status;

typedef enum IRU_ImuMode {
    IRU_IMU_MODE_RATE = 0,
    IRU_IMU_MODE_DELTA = 1
} IRU_ImuMode;

enum IRU_GnssFlags {
    IRU_GNSS_HAS_POS   = 1u << 0,
    IRU_GNSS_HAS_ALT   = 1u << 1,
    IRU_GNSS_HAS_VEL   = 1u << 2,
    IRU_GNSS_HAS_TRACK = 1u << 3
};

typedef struct IRU_ImuSample {
    uint64_t    timestamp_us;
    IRU_ImuMode mode;
    double      gyro[3];
    double      accel[3];
    double      dt_s;
} IRU_ImuSample;

typedef struct IRU_GnssSample {
    uint64_t timestamp_us;
    uint32_t valid_flags;
    double   lat_deg;
    double   lon_deg;
    double   alt_m;
    double   vel_ned[3];
    double   ground_speed_mps;
    double   track_true_deg;
    double   h_acc_m;
    double   v_acc_m;
    double   vel_acc_mps;
} IRU_GnssSample;

typedef struct IRU_MagSample {
    uint64_t timestamp_us;
    double   heading_mag_deg;
    double   heading_acc_deg;
} IRU_MagSample;

typedef struct IRU_InitState {
    uint64_t timestamp_us;
    double   lat_deg;
    double   lon_deg;
    double   alt_m;
    double   vel_ned[3];
    double   roll_deg;
    double   pitch_deg;
    double   heading_deg;
    bool     heading_is_magnetic;
} IRU_InitState;

typedef struct IRU_Config {
    double           gyro_noise_rad_s_sqrthz;
    double           accel_noise_m_s2_sqrthz;
    double           gyro_bias_rw_rad_s2_sqrthz;
    double           accel_bias_rw_m_s3_sqrthz;
    double           gyro_bias_tau_s;
    double           accel_bias_tau_s;
    double           default_gnss_h_acc_m;
    double           default_gnss_v_acc_m;
    double           default_gnss_vel_acc_mps;
    double           default_mag_heading_acc_deg;
    double           init_pos_h_sigma_m;
    double           init_pos_v_sigma_m;
    double           init_vel_sigma_mps;
    double           init_tilt_sigma_deg;
    double           init_heading_sigma_deg;
    double           init_accel_bias_sigma_m_s2;
    double           init_gyro_bias_sigma_rad_s;
    double           gnss_timeout_s;
    double           innovation_gate_sigma;
    double           decimal_year;
    const WMM_Model *wmm_model;
} IRU_Config;

typedef struct IRU_Context {
    IRU_Config cfg;
    IRU_Status status;

    uint64_t last_imu_us;
    uint64_t last_gnss_us;
    bool     has_imu_time;
    bool     has_gnss_fix;

    double lat_rad;
    double lon_rad;
    double alt_m;
    double vel_ned[3];
    double q_bn[4];
    double accel_bias[3];
    double gyro_bias[3];

    double P[IRU_ESKF_DIM][IRU_ESKF_DIM];
} IRU_Context;

typedef struct IRU_Output {
    uint64_t           timestamp_us;
    IRU_Status         status;
    double             lat_deg;
    double             lon_deg;
    double             alt_m;
    double             roll_deg;
    double             pitch_deg;
    double             heading_true_deg;
    double             heading_mag_deg;
    double             q_bn[4];
    double             vel_ned[3];
    double             ground_speed_mps;
    double             vertical_speed_mps;
    double             track_true_deg;
    double             track_mag_deg;
    double             accel_bias[3];
    double             gyro_bias[3];
    double             pos_h_sigma_m;
    double             pos_v_sigma_m;
    double             heading_sigma_deg;
    enum BLACKOUT_ZONE mag_boz;
} IRU_Output;

OPENADIRU_API void iru_config_default_rlg(IRU_Config *cfg);
OPENADIRU_API void iru_config_default_mems(IRU_Config *cfg);

OPENADIRU_API int  iru_init(IRU_Context *ctx, const IRU_Config *cfg, const IRU_InitState *init);
OPENADIRU_API int  iru_feed_imu(IRU_Context *ctx, const IRU_ImuSample *imu);
OPENADIRU_API int  iru_feed_gnss(IRU_Context *ctx, const IRU_GnssSample *gnss);
OPENADIRU_API int  iru_feed_mag(IRU_Context *ctx, const IRU_MagSample *mag);
OPENADIRU_API int  iru_feed_baro_alt(IRU_Context *ctx, uint64_t timestamp_us, double alt_m, double acc_m);
OPENADIRU_API int  iru_get_output(const IRU_Context *ctx, IRU_Output *out);

OPENADIRU_API double             iru_get_magnetic_offset_ex(double longitude_deg, double latitude_deg,
                                                            double alt_m, double decimal_year);
OPENADIRU_API double             iru_get_magnetic_offset(double longitude_deg, double latitude_deg);
OPENADIRU_API double             iru_get_true_heading(double longitude_deg, double latitude_deg,
                                                      double magnetic_heading_deg);
OPENADIRU_API double             iru_get_magnetic_heading(double longitude_deg, double latitude_deg,
                                                          double true_heading_deg);
OPENADIRU_API enum BLACKOUT_ZONE iru_get_boz(double longitude_deg, double latitude_deg);

#ifdef __cplusplus
}
#endif

#endif /* OPENADIRU_IRU_H */
