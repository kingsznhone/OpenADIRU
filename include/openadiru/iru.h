//===-- openadiru/iru.h - Inertial Reference Unit (15-state ESKF) -*- C23 -*-===//
//
// Part of the OpenADIRU Project, under the GPLv3
// See https://www.gnu.org/licenses/gpl-3.0.en.html#license-text for license information.
//
//===----------------------------------------------------------------------===//

#ifndef OPENADIRU_IRU_H
#define OPENADIRU_IRU_H

#include "openadiru/export.h"
#include "openadiru/geo.h"
#include "openadiru/wmm.h"

#ifdef __cplusplus
extern "C" {
#endif

#define IRU_ESKF_DIM 15
static_assert(IRU_ESKF_DIM == 15);

typedef enum IRU_Error OPENADIRU_ENUM_BASE(int32_t) {
    IRU_OK = 0,
    IRU_ERR_NULL_ARG = -1,
    IRU_ERR_NOT_INITIALIZED = -2,
    IRU_ERR_INVALID_DT = -3,
    IRU_ERR_INVALID_DATA = -4,
    IRU_ERR_OUTLIER_REJECTED = -5,
    IRU_ERR_LAT_MISMATCH = -6,
    IRU_ERR_MOTION_DETECTED = -7,
    IRU_ERR_HIGH_LATITUDE = -8
} IRU_Error;

typedef enum IRU_Status OPENADIRU_ENUM_BASE(uint8_t) {
    IRU_STATUS_UNINITIALIZED = 0,
    IRU_STATUS_NAV = 1,
    IRU_STATUS_DEAD_RECKONING = 2,
    IRU_STATUS_FAULT = 3,
    IRU_STATUS_ALIGNING = 4
} IRU_Status;

typedef enum IRU_AlignMode OPENADIRU_ENUM_BASE(uint8_t) {
    IRU_ALIGN_GYROCOMPASS = 0, /* RLG/FOG: gravity leveling + Earth-rate gyrocompassing */
    IRU_ALIGN_MAG         = 1  /* MEMS: gravity leveling + magnetometer/WMM heading aiding */
} IRU_AlignMode;

typedef enum IRU_AlignStage OPENADIRU_ENUM_BASE(uint8_t) {
    IRU_ALIGN_STAGE_IDLE     = 0,
    IRU_ALIGN_STAGE_COARSE   = 1,
    IRU_ALIGN_STAGE_FINE     = 2,
    IRU_ALIGN_STAGE_COMPLETE = 3
} IRU_AlignStage;

typedef enum IRU_ImuMode OPENADIRU_ENUM_BASE(uint8_t) {
    IRU_IMU_MODE_RATE = 0,
    IRU_IMU_MODE_DELTA = 1
} IRU_ImuMode;

enum IRU_GnssFlags OPENADIRU_ENUM_BASE(uint32_t) {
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
    double           gnss_lever_arm_b[3];     /* IMU-to-GNSS lever arm in FRD body frame (m) */
    uint32_t         gnss_reacq_reject_count; /* Consecutive consistent rejects before Tier-1 reacq (0 = off) */
    bool             gnss_reacq_reset_biases; /* false = preserve converged IMU biases during Tier-1 reacq */
    double           decimal_year;
    const WMM_Model *wmm_model;
} IRU_Config;

typedef struct IRU_AlignConfig {
    IRU_AlignMode mode;
    double        lat_deg;                  /* Entered present position latitude (deg) */
    double        lon_deg;                  /* Entered present position longitude (deg) */
    double        alt_m;                    /* Entered present position altitude (m) */
    double        coarse_duration_s;        /* Stage 1 analytic averaging duration (s) */
    double        fine_duration_s;          /* Stage 2 ZUPT ESKF duration (s; 0 = coarse only) */
    double        zupt_vel_sigma_mps;       /* ZUPT velocity measurement noise (m/s) */
    double        max_lat_mismatch_deg;     /* Latitude cross-check limit (deg; <=0 disables) */
    double        max_gyrocompass_lat_deg;  /* Maximum |lat| for pure gyrocompassing (deg) */
    double        motion_accel_thresh_m_s2; /* Coarse excess motion | |f| - g | limit (<=0 off) */
    double        motion_gyro_thresh_rad_s; /* Coarse excess motion |omega| limit (<=0 off) */
    bool          has_known_heading;        /* Optional external true heading override */
    double        known_heading_deg;        /* External true heading (deg) when override enabled */
} IRU_AlignConfig;

typedef struct IRU_AlignStatus {
    IRU_AlignStage stage;
    double         progress;            /* 0.0 .. 1.0 */
    double         elapsed_s;
    double         roll_deg;
    double         pitch_deg;
    double         heading_true_deg;
    double         heading_sigma_deg;
    bool           has_estimated_lat;
    double         estimated_lat_deg;   /* Latitude inferred from gravity & Earth-rate angle */
    double         lat_residual_deg;    /* estimated_lat_deg - entered lat_deg */
    bool           lat_mismatch;        /* True if |lat_residual_deg| > max_lat_mismatch_deg */
    bool           motion_detected;     /* True if last coarse sample triggered motion restart */
    uint32_t       motion_restarts;
} IRU_AlignStatus;

typedef struct IRU_AlignState {
    IRU_AlignConfig cfg;
    IRU_AlignStage  stage;
    double          coarse_elapsed_s;
    double          fine_elapsed_s;
    double          zupt_accum_s;
    double          sum_accel[3];
    double          sum_gyro[3];
    double          sum_dt;
    double          sum_mag_sin;
    double          sum_mag_cos;
    uint32_t        mag_samples;
    bool            has_estimated_lat;
    double          estimated_lat_deg;
    double          lat_residual_deg;
    bool            lat_mismatch;
    bool            motion_detected;
    uint32_t        motion_restarts;
} IRU_AlignState;

typedef struct IRU_Context {
    IRU_Config cfg;
    IRU_Status status;

    uint64_t last_imu_us;
    uint64_t last_gnss_us;
    bool     has_imu_time;
    bool     has_gnss_fix;
    uint32_t gnss_reject_streak;

    /* Authoritative singularity-free Wander-Azimuth navigation state */
    double q_we[4];     /* Wander-frame to ECEF unit quaternion (encodes lat, lon, wander) */
    double vel_w[3];    /* Velocity in wander-azimuth local-level frame (m/s) */
    double q_bw[4];     /* FRD body to wander-azimuth local-level unit quaternion */
    double wander_rad;  /* Azimuth of wander +X axis clockwise from True North (rad) */

    /* Synchronized geodetic / NED projections (kept updated for compatibility) */
    double lat_rad;
    double lon_rad;
    double alt_m;
    double vel_ned[3];
    double q_bn[4];
    double accel_bias[3];
    double gyro_bias[3];

    /* Previous IMU increments for Savage two-sample coning & sculling + lever-arm rate */
    bool   has_prev_delta;
    double prev_dt_s;
    double prev_dtheta[3];
    double prev_dv[3];
    double last_omega_ib_b[3];

    /* Rejected GNSS kinematic self-consistency tracker for safe reacquisition */
    bool     has_rejected_gnss;
    uint64_t last_rejected_gnss_us;
    double   last_rejected_lat_rad;
    double   last_rejected_lon_rad;
    double   last_rejected_alt_m;
    double   last_rejected_vel_ned[3];

    double P[IRU_ESKF_DIM][IRU_ESKF_DIM];

    /* Static self-alignment state (active when status == IRU_STATUS_ALIGNING) */
    IRU_AlignState align;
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
    double             wander_angle_deg;
    double             grid_heading_deg;
} IRU_Output;

OPENADIRU_API void iru_config_default_rlg(IRU_Config *cfg);
OPENADIRU_API void iru_config_default_mems(IRU_Config *cfg);

[[nodiscard]] OPENADIRU_API int iru_init(IRU_Context *ctx, const IRU_Config *cfg, const IRU_InitState *init);

OPENADIRU_API void iru_align_config_default(IRU_AlignConfig *acfg, IRU_AlignMode mode);
[[nodiscard]] OPENADIRU_API int iru_align_init(IRU_Context *ctx, const IRU_Config *cfg, const IRU_AlignConfig *acfg);
[[nodiscard]] OPENADIRU_API int iru_align_feed_imu(IRU_Context *ctx, const IRU_ImuSample *imu);
[[nodiscard]] OPENADIRU_API int iru_align_feed_mag(IRU_Context *ctx, const IRU_MagSample *mag);
[[nodiscard]] OPENADIRU_API int iru_align_get_status(const IRU_Context *ctx, IRU_AlignStatus *out);

[[nodiscard]] OPENADIRU_API int iru_feed_imu(IRU_Context *ctx, const IRU_ImuSample *imu);
[[nodiscard]] OPENADIRU_API int iru_feed_gnss(IRU_Context *ctx, const IRU_GnssSample *gnss);
[[nodiscard]] OPENADIRU_API int iru_feed_mag(IRU_Context *ctx, const IRU_MagSample *mag);
[[nodiscard]] OPENADIRU_API int iru_feed_baro_alt(IRU_Context *ctx, uint64_t timestamp_us, double alt_m, double acc_m);
[[nodiscard]] OPENADIRU_API int iru_get_output(const IRU_Context *ctx, IRU_Output *out);

[[nodiscard]] OPENADIRU_API double             iru_get_magnetic_offset_ex(double longitude_deg, double latitude_deg,
                                                                          double alt_m, double decimal_year);
[[nodiscard]] OPENADIRU_API double             iru_get_magnetic_offset(double longitude_deg, double latitude_deg);
[[nodiscard]] OPENADIRU_API double             iru_get_true_heading(double longitude_deg, double latitude_deg,
                                                                    double magnetic_heading_deg);
[[nodiscard]] OPENADIRU_API double             iru_get_magnetic_heading(double longitude_deg, double latitude_deg,
                                                                        double true_heading_deg);
[[nodiscard]] OPENADIRU_API enum BLACKOUT_ZONE iru_get_boz(double longitude_deg, double latitude_deg);

#ifdef __cplusplus
}
#endif

#endif /* OPENADIRU_IRU_H */
