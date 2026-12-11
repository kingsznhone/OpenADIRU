//===-- visualizer/wasm/sim_engine.c - OpenADIRU WASM Simulator -*- C23 -*-===//
//
// Multi-aircraft flight dynamics & virtual sensor simulator compiled directly
// to WebAssembly alongside the real ISO C23 OpenADIRU library.
//
//===----------------------------------------------------------------------===//

#include "openadiru/openadiru.h"
#include <math.h>
#include <stdint.h>
#include <string.h>

#define SIM_MAX_AIRCRAFT    24
#define SIM_STRIDE_DOUBLES  51
#define SIM_MAX_ROUTE_PTS   360
#define SIM_EXPORT(name)    __attribute__((export_name(#name)))

typedef enum SimRouteType : int32_t {
    SIM_ROUTE_GREAT_CIRCLE  = 0,
    SIM_ROUTE_FIGURE8       = 1,
    SIM_ROUTE_CLIMB_DESCENT = 2,
    SIM_ROUTE_ORBIT         = 3
} SimRouteType;

typedef enum SimAircraftType : int32_t {
    SIM_AC_C172    = 0, /* Local training GA piston (~1.2 km, ~58 m/s, MEMS) */
    SIM_AC_KINGAIR = 1, /* Cross-country twin turboprop (~7.6 km, ~155 m/s, RLG) */
    SIM_AC_B737    = 2, /* Domestic narrow-body jetliner (~10.6 km, ~232 m/s, RLG) */
    SIM_AC_B777    = 3, /* Intercontinental wide-body (~11.8 km, ~252 m/s, RLG) */
    SIM_AC_SR71    = 4  /* High-altitude supersonic reconnaissance (~24.4 km, Mach 3.2, RLG) */
} SimAircraftType;

typedef enum SimFaultBit : uint32_t {
    SIM_FLT_GPS_OUTAGE    = (1u << 0),
    SIM_FLT_GPS_SPOOF     = (1u << 1),
    SIM_FLT_PITOT_ICE     = (1u << 2),
    SIM_FLT_STATIC_BLOCK  = (1u << 3),
    SIM_FLT_PITOT_TRAPPED = (1u << 4),
    SIM_FLT_TAT_FAULT     = (1u << 5),
    SIM_FLT_AOA_JAM       = (1u << 6),
    SIM_FLT_GPS_RAMP      = (1u << 7),
    SIM_FLT_GYRO_RUNAWAY  = (1u << 8),
    SIM_FLT_GNSS_JAMMING  = (1u << 9),
    SIM_FLT_WIND_SHEAR    = (1u << 10)
} SimFaultBit;

typedef struct SimAircraft {
    bool            active;
    SimRouteType    route_type;
    SimAircraftType aircraft_type;
    bool            is_mems;
    uint32_t        fault_mask;
    double          frozen_ps_pa;
    double          frozen_pt_pa;
    double          frozen_aoa_deg;
    double          spoof_ramp_m;

    /* Route parameters & initial anchor for exact planned-path sampling */
    double base_speed_mps;
    double base_alt_m;
    double route_phase;
    double route_period_s;
    double route_amp;
    double cycle_duration_s;

    double init_lat_rad;
    double init_lon_rad;
    double init_alt_m;
    double init_hdg_rad;
    double init_time_s;
    double gc_r0[3];     /* Analytic closed Great Circle start unit vector (ECEF) */
    double gc_t0[3];     /* Analytic closed Great Circle initial tangent unit vector (ECEF) */
    double gc_omega;     /* Analytic closed Great Circle angular rate (rad/s) */

    /* Exact kinematic truth (WGS-84 + NED + Z-Y-X Euler) */
    double lat_rad;
    double lon_rad;
    double alt_m;
    double hdg_rad;      /* Planned ground track angle */
    double crab_rad;     /* Aerodynamic crab angle (nose_hdg = track + crab) */
    double roll_rad;
    double pitch_rad;
    double vh_mps;
    double vd_mps;

    /* True sensor biases for virtual IMU */
    double true_ba[3];
    double true_bg[3];

    /* Sub-rate accumulators */
    double gnss_accum_s;
    double adc_accum_s;
    double last_true_wind_spd;
    double last_true_wind_dir;
    double last_true_tas;

    /* Real OpenADIRU instances */
    IRU_Context iru;
    ADC_Context adc;
} SimAircraft;

static SimAircraft g_fleet[SIM_MAX_AIRCRAFT] = {};
static int         g_fleet_count = 0;
static double      g_sim_time_s = 0.0;
static uint64_t    g_rng = 0x9E37'79B9'7F4A'7C15ULL;
static double      g_telemetry[SIM_MAX_AIRCRAFT * SIM_STRIDE_DOUBLES] = {};
static double      g_route_buf[SIM_MAX_ROUTE_PTS * 3] = {};

static constexpr double DEG2RAD = OPENADIRU_PI / 180.0;
static constexpr double RAD2DEG = 180.0 / OPENADIRU_PI;
static constexpr double PHYS_DT = 0.02; /* 50 Hz IMU / ESKF step */
/* First zero of Bessel J0(x): makes yaw(t) = J0_Z1 * sin(w*t) trace an exact closed Figure-8 */
static constexpr double BESSEL_J0_ZERO1 = 2.4048255576957728;

/* -------------------------------------------------------------------------- */
/* Deterministic PRNG                                                         */
/* -------------------------------------------------------------------------- */

static double rng_uniform(void) {
    uint64_t x = g_rng;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    g_rng = x;
    return (double)((x * 2'685'821'657'736'338'717ULL) >> 11) * (1.0 / 9'007'199'254'740'992.0);
}

static double rng_normal(void) {
    double u1 = rng_uniform();
    double u2 = rng_uniform();
    if (u1 < 1.0e-12) u1 = 1.0e-12;
    return sqrt(-2.0 * log(u1)) * cos(2.0 * OPENADIRU_PI * u2);
}

/* -------------------------------------------------------------------------- */
/* Atmosphere, wind field & ideal IMU synthesis                               */
/* -------------------------------------------------------------------------- */

static void isa_atmosphere(double alt_m, double *ps_pa, double *temp_k) {
    if (alt_m < 0.0) alt_m = 0.0;
    get_isa_atmosphere(alt_m, ps_pa, temp_k);
}

static void global_wind_to(double lat_rad, double lon_rad, double alt_m, double *wn_to, double *we_to) {
    double alt_factor = alt_m / 11'000.0;
    if (alt_factor < 0.1) alt_factor = 0.1;
    if (alt_factor > 1.2) alt_factor = 1.2;
    double abs_lat = fabs(lat_rad * RAD2DEG);
    double jet = 32.0 * alt_factor * sin(2.0 * fabs(lat_rad));
    if (abs_lat < 15.0) jet = -8.0 * alt_factor;
    *we_to = jet + 6.0 * cos(2.0 * lon_rad + 0.0005 * g_sim_time_s);
    *wn_to = 7.0 * alt_factor * sin(3.0 * lon_rad - lat_rad);
}

static void compute_ideal_imu(double lat_rad, double alt_m,
                              const double v_ned[3], const double a_ned[3],
                              const double q_bn[4], const double omega_nb_b[3],
                              double gyro_b[3], double accel_b[3]) {
    double rm, rn;
    geo_wgs84_radii(lat_rad, &rm, &rn);
    double g = geo_wgs84_gravity(lat_rad, alt_m);
    double sin_lat = sin(lat_rad);
    double cos_lat = cos(lat_rad);
    if (fabs(cos_lat) < 1.0e-5) cos_lat = (cos_lat >= 0.0) ? 1.0e-5 : -1.0e-5;

    double omega_ie[3] = {OPENADIRU_WGS84_OMEGA_E * cos_lat, 0.0, -OPENADIRU_WGS84_OMEGA_E * sin_lat};
    double omega_en[3] = {
        v_ned[1] / (rn + alt_m),
        -v_ned[0] / (rm + alt_m),
        -(v_ned[1] * sin_lat / cos_lat) / (rn + alt_m)
    };
    double omega_in[3] = {
        omega_ie[0] + omega_en[0],
        omega_ie[1] + omega_en[1],
        omega_ie[2] + omega_en[2]
    };
    double cor_w[3] = {
        2.0 * omega_ie[0] + omega_en[0],
        2.0 * omega_ie[1] + omega_en[1],
        2.0 * omega_ie[2] + omega_en[2]
    };
    double cor_acc[3] = {
        cor_w[1] * v_ned[2] - cor_w[2] * v_ned[1],
        cor_w[2] * v_ned[0] - cor_w[0] * v_ned[2],
        cor_w[0] * v_ned[1] - cor_w[1] * v_ned[0]
    };
    double f_n[3] = {
        a_ned[0] + cor_acc[0],
        a_ned[1] + cor_acc[1],
        a_ned[2] + cor_acc[2] - g
    };

    double C_bn[3][3];
    geo_quat_to_dcm(q_bn, C_bn);
    for (int i = 0; i < 3; ++i) {
        double win_b = C_bn[0][i] * omega_in[0] + C_bn[1][i] * omega_in[1] + C_bn[2][i] * omega_in[2];
        gyro_b[i]  = omega_nb_b[i] + win_b;
        accel_b[i] = C_bn[0][i] * f_n[0] + C_bn[1][i] * f_n[1] + C_bn[2][i] * f_n[2];
    }
}

/* -------------------------------------------------------------------------- */
/* Exact closed-loop route kinematics                                         */
/* -------------------------------------------------------------------------- */

/* Analytic exact closed Great Circle kinematics (zero seam, zero polar kink) */
static void init_great_circle_basis(SimAircraft *ac) {
    double sl = sin(ac->init_lat_rad), cl = cos(ac->init_lat_rad);
    double sn = sin(ac->init_lon_rad), cn = cos(ac->init_lon_rad);
    double ch = cos(ac->init_hdg_rad), sh = sin(ac->init_hdg_rad);

    ac->gc_r0[0] = cl * cn;
    ac->gc_r0[1] = cl * sn;
    ac->gc_r0[2] = sl;

    double un[3] = {-sl * cn, -sl * sn, cl};
    double ue[3] = {-sn, cn, 0.0};
    for (int i = 0; i < 3; ++i) {
        ac->gc_t0[i] = ch * un[i] + sh * ue[i];
    }

    constexpr double r_mean_earth = 6'371'008.8;
    double r_orbit = r_mean_earth + ac->init_alt_m;
    ac->gc_omega = ac->base_speed_mps / r_orbit;
    ac->cycle_duration_s = (2.0 * OPENADIRU_PI) / ac->gc_omega;
}

static void eval_great_circle_state(const SimAircraft *ac, double t_rel,
                                    double *lat_out, double *lon_out,
                                    double vel_ned_out[3], double *trk_out) {
    double th = ac->gc_omega * t_rel;
    double c = cos(th), s = sin(th);

    double r[3], t[3];
    for (int i = 0; i < 3; ++i) {
        r[i] = ac->gc_r0[i] * c + ac->gc_t0[i] * s;
        t[i] = -ac->gc_r0[i] * s + ac->gc_t0[i] * c;
    }

    double r_xy = hypot(r[0], r[1]);
    double lat  = atan2(r[2], r_xy);
    double lon  = (r_xy > 1.0e-12) ? atan2(r[1], r[0]) : 0.0;

    if (lat_out != nullptr) *lat_out = lat;
    if (lon_out != nullptr) *lon_out = lon;

    if (vel_ned_out != nullptr || trk_out != nullptr) {
        double sl = sin(lat), cl = cos(lat);
        double sn = sin(lon), cn = cos(lon);
        double un[3] = {-sl * cn, -sl * sn, cl};
        double ue[3] = {-sn, cn, 0.0};

        double lat_dot = ac->gc_omega * (t[0] * un[0] + t[1] * un[1] + t[2] * un[2]);
        double lon_dot_cos = ac->gc_omega * (t[0] * ue[0] + t[1] * ue[1] + t[2] * ue[2]);

        double rm, rn;
        geo_wgs84_radii(lat, &rm, &rn);
        double vn = (rm + ac->init_alt_m) * lat_dot;
        double ve = (rn + ac->init_alt_m) * lon_dot_cos;

        if (vel_ned_out != nullptr) {
            vel_ned_out[0] = vn;
            vel_ned_out[1] = ve;
            vel_ned_out[2] = 0.0;
        }
        if (trk_out != nullptr) {
            *trk_out = geo_wrap_rad_2pi(atan2(ve, vn));
        }
    }
}

static void eval_route_kinematics_at(SimRouteType route_type,
                                     double base_speed_mps, double route_period_s,
                                     double route_amp, double route_phase,
                                     double lat_rad, double alt_m, double hdg_rad,
                                     double t_s,
                                     double *vh_out, double *vh_dot_out,
                                     double *vd_out, double *vd_dot_out,
                                     double *yaw_rate_out) {
    double rm, rn;
    geo_wgs84_radii(lat_rad, &rm, &rn);
    double cos_lat = cos(lat_rad);
    if (fabs(cos_lat) < 1.0e-5) cos_lat = (cos_lat >= 0.0) ? 1.0e-5 : -1.0e-5;

    double w = 2.0 * OPENADIRU_PI / route_period_s;
    double ph = w * t_s + route_phase;

    double vh = base_speed_mps;
    double vh_dot = 0.0;
    double vd = 0.0;
    double vd_dot = 0.0;
    double yaw_rate = 0.0;

    if (route_type == SIM_ROUTE_GREAT_CIRCLE) {
        double ve = vh * sin(hdg_rad);
        yaw_rate = (ve * sin(lat_rad) / cos_lat) / (rn + alt_m);
        if (fabs(lat_rad) > 88.0 * DEG2RAD) {
            yaw_rate += 0.04;
        }
    } else if (route_type == SIM_ROUTE_FIGURE8) {
        /* Exact Bessel-closed Figure-8 (heading swings +/- 2.40482556 rad) + 2-lobe altitude wave */
        double vs_amp = (route_amp > 0.0) ? route_amp : 8.0;
        yaw_rate = (BESSEL_J0_ZERO1 * w) * cos(ph);
        vd       = -vs_amp * sin(2.0 * ph);
        vd_dot   = -vs_amp * 2.0 * w * cos(2.0 * ph);
    } else if (route_type == SIM_ROUTE_CLIMB_DESCENT) {
        /* Large regional closed loop climbing/descending across 11 km tropopause */
        double amp_h = route_amp;
        vd       = -amp_h * w * cos(ph);
        vd_dot   =  amp_h * w * w * sin(ph);
        yaw_rate = w; /* 1 full 360-deg regional loop per climb/descent cycle */
    } else {
        /* SIM_ROUTE_ORBIT: exact closed banked holding circle */
        yaw_rate = route_amp;
    }

    *vh_out       = vh;
    *vh_dot_out   = vh_dot;
    *vd_out       = vd;
    *vd_dot_out   = vd_dot;
    *yaw_rate_out = yaw_rate;
}

static void eval_wind_at(const SimAircraft *ac, double lat_rad, double lon_rad, double alt_m,
                         double trk_rad, double *wn_to, double *we_to) {
    global_wind_to(lat_rad, lon_rad, alt_m, wn_to, we_to);
    if (ac->fault_mask & SIM_FLT_WIND_SHEAR) {
        /* Sudden 75 kt crosswind + gusting headwind microburst shear */
        double cross_n = -sin(trk_rad);
        double cross_e =  cos(trk_rad);
        double along_n =  cos(trk_rad);
        double along_e =  sin(trk_rad);
        double gust = 18.0 * sin(0.35 * g_sim_time_s);
        *wn_to += 38.0 * cross_n + gust * along_n;
        *we_to += 38.0 * cross_e + gust * along_e;
    }
}

static double compute_crab_rad(double vh, double trk_rad, double wn_to, double we_to) {
    double va_n = vh * cos(trk_rad) - wn_to;
    double va_e = vh * sin(trk_rad) - we_to;
    if (hypot(va_n, va_e) < 10.0) return 0.0;
    double crab = geo_wrap_rad_pi(atan2(va_e, va_n) - trk_rad);
    if (crab >  0.45) crab =  0.45;
    if (crab < -0.45) crab = -0.45;
    return crab;
}

static void init_aircraft_adiru(SimAircraft *ac) {
    IRU_Config iru_cfg = {};
    if (ac->is_mems) {
        iru_config_default_mems(&iru_cfg);
        iru_cfg.init_tilt_sigma_deg = 2.0;
        iru_cfg.init_heading_sigma_deg = 4.0;
        iru_cfg.init_gyro_bias_sigma_rad_s = 0.002;
        iru_cfg.init_accel_bias_sigma_m_s2 = 0.1;
        ac->true_bg[0] =  0.0008; ac->true_bg[1] = -0.0006; ac->true_bg[2] =  0.0011;
        ac->true_ba[0] =  0.06;   ac->true_ba[1] = -0.05;   ac->true_ba[2] =  0.04;
    } else {
        iru_config_default_rlg(&iru_cfg);
        ac->true_bg[0] =  2.0e-6; ac->true_bg[1] = -1.5e-6; ac->true_bg[2] =  2.5e-6;
        ac->true_ba[0] =  2.0e-3; ac->true_ba[1] = -1.5e-3; ac->true_ba[2] =  1.8e-3;
    }
    iru_cfg.innovation_gate_sigma = 5.0;
    iru_cfg.gnss_timeout_s = 3.0;
    iru_cfg.decimal_year = 2026.9;

    double att_err = ac->is_mems ? 1.5 : 0.08;
    IRU_InitState init = {
        .timestamp_us = (uint64_t)(g_sim_time_s * 1'000'000.0),
        .lat_deg = ac->lat_rad * RAD2DEG,
        .lon_deg = ac->lon_rad * RAD2DEG,
        .alt_m   = ac->alt_m,
        .vel_ned = {ac->vh_mps * cos(ac->hdg_rad), ac->vh_mps * sin(ac->hdg_rad), ac->vd_mps},
        .roll_deg  = ac->roll_rad * RAD2DEG + att_err * 0.5,
        .pitch_deg = ac->pitch_rad * RAD2DEG - att_err * 0.4,
        .heading_deg = geo_wrap_deg_360((ac->hdg_rad + ac->crab_rad) * RAD2DEG + att_err * 1.2),
        .heading_is_magnetic = false
    };
    (void)iru_init(&ac->iru, &iru_cfg, &init);

    ADC_Config adc_cfg = {};
    adc_config_default(&adc_cfg);
    adc_cfg.pressure_lpf_tau_s = 0.25;
    adc_cfg.vsi_lpf_tau_s = 1.5;
    adc_cfg.cas_rate_lpf_tau_s = 1.5;
    (void)adc_init(&ac->adc, &adc_cfg);

    ac->gnss_accum_s = 0.0;
    ac->adc_accum_s = 0.0;
}

static int add_aircraft(SimAircraftType ac_type, SimRouteType route, double lat_deg, double lon_deg,
                        double alt_m, double hdg_deg, double speed_mps,
                        bool is_mems, double period_s, double amp) {
    if (g_fleet_count >= SIM_MAX_AIRCRAFT) return -1;
    int idx = g_fleet_count++;
    SimAircraft *ac = &g_fleet[idx];

    double cycle_s = period_s;
    if (route == SIM_ROUTE_GREAT_CIRCLE) {
        cycle_s = (2.0 * OPENADIRU_PI * (OPENADIRU_WGS84_A + alt_m)) / speed_mps;
    } else if (route == SIM_ROUTE_ORBIT) {
        cycle_s = (2.0 * OPENADIRU_PI) / fabs(amp);
    }

    double lat_r = lat_deg * DEG2RAD;
    double lon_r = geo_wrap_rad_pi(lon_deg * DEG2RAD);
    double hdg_r = geo_wrap_rad_2pi(hdg_deg * DEG2RAD);

    *ac = (SimAircraft){
        .active           = true,
        .route_type       = route,
        .aircraft_type    = ac_type,
        .is_mems          = is_mems,
        .base_speed_mps   = speed_mps,
        .base_alt_m       = alt_m,
        .route_phase      = 0.0,
        .route_period_s   = period_s,
        .route_amp        = amp,
        .cycle_duration_s = cycle_s,
        .init_lat_rad     = lat_r,
        .init_lon_rad     = lon_r,
        .init_alt_m       = alt_m,
        .init_hdg_rad     = hdg_r,
        .init_time_s      = g_sim_time_s,
        .lat_rad          = lat_r,
        .lon_rad          = lon_r,
        .alt_m            = alt_m,
        .hdg_rad          = hdg_r,
        .vh_mps           = speed_mps
    };

    if (route == SIM_ROUTE_GREAT_CIRCLE) {
        init_great_circle_basis(ac);
        double v0[3], trk0;
        eval_great_circle_state(ac, 0.0, &ac->lat_rad, &ac->lon_rad, v0, &trk0);
        ac->hdg_rad   = trk0;
        ac->vh_mps    = hypot(v0[0], v0[1]);
        ac->vd_mps    = 0.0;
        ac->roll_rad  = 0.0;
        ac->pitch_rad = 0.0;
    } else {
        double vh, vh_dot, vd, vd_dot, yaw_rate;
        eval_route_kinematics_at(ac->route_type, ac->base_speed_mps, ac->route_period_s,
                                 ac->route_amp, ac->route_phase,
                                 ac->lat_rad, ac->alt_m, ac->hdg_rad, 0.0,
                                 &vh, &vh_dot, &vd, &vd_dot, &yaw_rate);
        double g = geo_wgs84_gravity(ac->lat_rad, ac->alt_m);
        double lat_acc = vh * yaw_rate;
        ac->vh_mps    = vh;
        ac->vd_mps    = vd;
        ac->roll_rad  = atan2(lat_acc, g);
        ac->pitch_rad = atan2(-vd, vh);
        if (ac->roll_rad >  0.70) ac->roll_rad =  0.70;
        if (ac->roll_rad < -0.70) ac->roll_rad = -0.70;
        if (ac->pitch_rad >  0.35) ac->pitch_rad =  0.35;
        if (ac->pitch_rad < -0.35) ac->pitch_rad = -0.35;
    }

    double wn0, we0;
    eval_wind_at(ac, ac->lat_rad, ac->lon_rad, ac->alt_m, ac->hdg_rad, &wn0, &we0);
    ac->crab_rad = compute_crab_rad(ac->vh_mps, ac->hdg_rad, wn0, we0);

    init_aircraft_adiru(ac);
    return idx;
}

static void step_aircraft(SimAircraft *ac, double dt, uint64_t t_us) {
    double rm, rn;
    geo_wgs84_radii(ac->lat_rad, &rm, &rn);
    double g = geo_wgs84_gravity(ac->lat_rad, ac->alt_m);
    double cos_lat = cos(ac->lat_rad);
    if (fabs(cos_lat) < 1.0e-5) cos_lat = (cos_lat >= 0.0) ? 1.0e-5 : -1.0e-5;

    double t_rel = g_sim_time_s - ac->init_time_s;
    double vh = ac->base_speed_mps, vh_dot = 0.0, vd = 0.0, vd_dot = 0.0, yaw_rate = 0.0;
    double trk_mid = ac->hdg_rad;
    double v_mid[3] = {0.0, 0.0, 0.0};
    double a_mid[3] = {0.0, 0.0, 0.0};
    double gc_lat1 = ac->lat_rad, gc_lon1 = ac->lon_rad, gc_trk1 = ac->hdg_rad;
    double lat_eval = ac->lat_rad;

    if (ac->route_type == SIM_ROUTE_GREAT_CIRCLE) {
        double lat0, lon0, v0[3], trk0;
        double v1[3];
        eval_great_circle_state(ac, t_rel,      &lat0,    &lon0,    v0, &trk0);
        eval_great_circle_state(ac, t_rel + dt, &gc_lat1, &gc_lon1, v1, &gc_trk1);

        double inv_dt = 1.0 / dt;
        for (int i = 0; i < 3; ++i) {
            v_mid[i] = 0.5 * (v0[i] + v1[i]);
            a_mid[i] = (v1[i] - v0[i]) * inv_dt;
        }
        vh       = hypot(v_mid[0], v_mid[1]);
        yaw_rate = geo_wrap_rad_pi(gc_trk1 - trk0) * inv_dt;
        trk_mid  = geo_wrap_rad_2pi(trk0 + 0.5 * yaw_rate * dt);
        lat_eval = 0.5 * (lat0 + gc_lat1);
    } else {
        eval_route_kinematics_at(ac->route_type, ac->base_speed_mps, ac->route_period_s,
                                 ac->route_amp, ac->route_phase,
                                 ac->lat_rad, ac->alt_m, ac->hdg_rad, t_rel,
                                 &vh, &vh_dot, &vd, &vd_dot, &yaw_rate);
        trk_mid = ac->hdg_rad + 0.5 * yaw_rate * dt;
        v_mid[0] = vh * cos(trk_mid);
        v_mid[1] = vh * sin(trk_mid);
        v_mid[2] = vd;
        a_mid[0] = vh_dot * cos(trk_mid) - vh * yaw_rate * sin(trk_mid);
        a_mid[1] = vh_dot * sin(trk_mid) + vh * yaw_rate * cos(trk_mid);
        a_mid[2] = vd_dot;
    }

    double lat_acc = (ac->route_type == SIM_ROUTE_GREAT_CIRCLE) ? 0.0 : (vh * yaw_rate);
    double target_roll  = atan2(lat_acc, g);
    if (target_roll >  0.70) target_roll =  0.70;
    if (target_roll < -0.70) target_roll = -0.70;
    double target_pitch = atan2(-vd, vh);
    if (target_pitch >  0.35) target_pitch =  0.35;
    if (target_pitch < -0.35) target_pitch = -0.35;

    double roll_rate  = (target_roll - ac->roll_rad) / 0.6;
    double pitch_rate = (target_pitch - ac->pitch_rad) / 0.6;

    double roll_mid  = ac->roll_rad  + 0.5 * roll_rate * dt;
    double pitch_mid = ac->pitch_rad + 0.5 * pitch_rate * dt;

    /* Real aerodynamic wind crabbing: fuselage crabs into wind so ground track stays on planned route */
    double wn_to, we_to;
    eval_wind_at(ac, ac->lat_rad, ac->lon_rad, ac->alt_m, trk_mid, &wn_to, &we_to);
    double target_crab = compute_crab_rad(vh, trk_mid, wn_to, we_to);
    double crab_rate   = geo_wrap_rad_pi(target_crab - ac->crab_rad) / 1.4;
    double nose_hdg_mid  = trk_mid + ac->crab_rad + 0.5 * crab_rate * dt;
    double nose_yaw_rate = yaw_rate + crab_rate;

    double q_mid[4];
    geo_euler_to_quat(roll_mid, pitch_mid, nose_hdg_mid, q_mid);

    double omega_nb_b[3] = {
        roll_rate - nose_yaw_rate * sin(pitch_mid),
        pitch_rate * cos(roll_mid) + nose_yaw_rate * sin(roll_mid) * cos(pitch_mid),
        -pitch_rate * sin(roll_mid) + nose_yaw_rate * cos(roll_mid) * cos(pitch_mid)
    };

    double gi[3], ai[3];
    compute_ideal_imu(lat_eval, ac->alt_m, v_mid, a_mid, q_mid, omega_nb_b, gi, ai);

    double g_std = ac->iru.cfg.gyro_noise_rad_s_sqrthz / sqrt(dt);
    double a_std = ac->iru.cfg.accel_noise_m_s2_sqrthz / sqrt(dt);
    IRU_ImuSample imu = {.timestamp_us = t_us, .mode = IRU_IMU_MODE_RATE, .dt_s = dt};
    double runaway_g[3] = {0.0, 0.0, 0.0};
    if (ac->fault_mask & SIM_FLT_GYRO_RUNAWAY) {
        /* Sudden 0.46 deg/s roll & 0.29 deg/s yaw gyro bias runaway */
        runaway_g[0] =  0.008;
        runaway_g[2] = -0.005;
    }
    for (int i = 0; i < 3; ++i) {
        imu.gyro[i]  = gi[i] + ac->true_bg[i] + runaway_g[i] + g_std * rng_normal();
        imu.accel[i] = ai[i] + ac->true_ba[i] + a_std * rng_normal();
    }
    (void)iru_feed_imu(&ac->iru, &imu);

    if (ac->route_type == SIM_ROUTE_GREAT_CIRCLE) {
        ac->lat_rad = gc_lat1;
        ac->lon_rad = gc_lon1;
        ac->hdg_rad = gc_trk1;
    } else {
        ac->hdg_rad = geo_wrap_rad_2pi(ac->hdg_rad + yaw_rate * dt);
        ac->lat_rad += v_mid[0] / (rm + ac->alt_m) * dt;
        if (ac->lat_rad >  89.5 * DEG2RAD) ac->lat_rad =  89.5 * DEG2RAD;
        if (ac->lat_rad < -89.5 * DEG2RAD) ac->lat_rad = -89.5 * DEG2RAD;
        ac->lon_rad = geo_wrap_rad_pi(ac->lon_rad + v_mid[1] / ((rn + ac->alt_m) * cos_lat) * dt);
    }
    ac->crab_rad  = geo_wrap_rad_pi(ac->crab_rad + crab_rate * dt);
    ac->roll_rad  += roll_rate * dt;
    ac->pitch_rad += pitch_rate * dt;
    ac->vh_mps    = vh;
    ac->vd_mps    = vd;
    ac->alt_m     -= vd * dt;
    if (ac->alt_m < 300.0) ac->alt_m = 300.0;

    if (ac->fault_mask & SIM_FLT_GPS_RAMP) {
        /* Slow 4.0 m/s ramp drift designed to slip under chi-squared innovation gate */
        ac->spoof_ramp_m += 4.0 * dt;
    } else {
        ac->spoof_ramp_m = 0.0;
    }

    /* 1 Hz GNSS aiding */
    ac->gnss_accum_s += dt;
    if (ac->gnss_accum_s >= 1.0 - 1.0e-6) {
        ac->gnss_accum_s = 0.0;
        bool gps_out = (ac->fault_mask & SIM_FLT_GPS_OUTAGE) != 0;
        bool jamming = (ac->fault_mask & SIM_FLT_GNSS_JAMMING) != 0;
        bool dropped = jamming && (rng_uniform() < 0.45);
        if (!gps_out && !dropped) {
            double h_sig   = jamming ? 55.0 : 1.8;
            double v_sig   = jamming ? 70.0 : 2.5;
            double vel_sig = jamming ? 2.6  : 0.12;
            double spoof_lat = (ac->fault_mask & SIM_FLT_GPS_SPOOF) ? 0.005 : 0.0;
            double ramp_lat  = (ac->spoof_ramp_m * 0.7071) / (rm + ac->alt_m) * RAD2DEG;
            double ramp_lon  = (ac->spoof_ramp_m * 0.7071) / ((rn + ac->alt_m) * cos_lat) * RAD2DEG;
            double ramp_vel  = (ac->fault_mask & SIM_FLT_GPS_RAMP) ? (4.0 * 0.7071) : 0.0;
            IRU_GnssSample gps = {
                .timestamp_us = t_us,
                .valid_flags = IRU_GNSS_HAS_POS | IRU_GNSS_HAS_ALT | IRU_GNSS_HAS_VEL,
                .lat_deg = ac->lat_rad * RAD2DEG + spoof_lat + ramp_lat + (h_sig * rng_normal()) / (rm + ac->alt_m) * RAD2DEG,
                .lon_deg = ac->lon_rad * RAD2DEG + ramp_lon + (h_sig * rng_normal()) / ((rn + ac->alt_m) * cos_lat) * RAD2DEG,
                .alt_m   = ac->alt_m + v_sig * rng_normal(),
                .vel_ned = {
                    vh * cos(ac->hdg_rad) + ramp_vel + vel_sig * rng_normal(),
                    vh * sin(ac->hdg_rad) + ramp_vel + vel_sig * rng_normal(),
                    vd + vel_sig * rng_normal()
                },
                .h_acc_m = h_sig, .v_acc_m = v_sig, .vel_acc_mps = vel_sig
            };
            (void)iru_feed_gnss(&ac->iru, &gps);
        }

        /* 1 Hz Flux-Valve Magnetometer aiding (automatically rejected by OpenADIRU in polar BOZ) */
        double true_hdg_deg = geo_wrap_deg_360((ac->hdg_rad + ac->crab_rad) * RAD2DEG);
        double var_deg = iru_get_magnetic_offset_ex(ac->lon_rad * RAD2DEG, ac->lat_rad * RAD2DEG,
                                                    ac->alt_m, ac->iru.cfg.decimal_year);
        IRU_MagSample mag = {
            .timestamp_us = t_us,
            .heading_mag_deg = geo_wrap_deg_360(true_hdg_deg - var_deg + 1.2 * rng_normal()),
            .heading_acc_deg = 2.0
        };
        (void)iru_feed_mag(&ac->iru, &mag);
    }

    /* 10 Hz Air Data probe synthesis */
    ac->adc_accum_s += dt;
    if (ac->adc_accum_s >= 0.1 - 1.0e-6) {
        ac->adc_accum_s = 0.0;
        double ps_true, sat_true;
        isa_atmosphere(ac->alt_m, &ps_true, &sat_true);

        double wn_adc, we_adc;
        eval_wind_at(ac, ac->lat_rad, ac->lon_rad, ac->alt_m, ac->hdg_rad, &wn_adc, &we_adc);
        ac->last_true_wind_spd = hypot(wn_adc, we_adc);
        ac->last_true_wind_dir = geo_wrap_deg_360(atan2(-we_adc, -wn_adc) * RAD2DEG);

        double va_n = vh * cos(ac->hdg_rad) - wn_adc;
        double va_e = vh * sin(ac->hdg_rad) - we_adc;
        double tas_true = hypot(va_n, va_e);
        if (tas_true < 20.0) tas_true = 20.0;
        ac->last_true_tas = tas_true;

        double a_sound = get_sonic_speed(sat_true);
        double mach_true = tas_true / a_sound;
        if (mach_true > 3.8) mach_true = 3.8;

        double pt_true;
        if (mach_true <= 1.0) {
            pt_true = ps_true * pow(1.0 + 0.2 * mach_true * mach_true, 3.5);
        } else {
            /* Rayleigh supersonic Pitot-tube formula with normal bow shock (gamma = 1.4) */
            double m2 = mach_true * mach_true;
            pt_true = ps_true * pow(1.2 * m2, 3.5) * pow(2.4 / (2.8 * m2 - 0.4), 2.5);
        }
        double tat_true = sat_true * (1.0 + 0.2 * ac->adc.cfg.tat_recovery_factor * mach_true * mach_true);
        double aoa_true = (ac->aircraft_type == SIM_AC_SR71)
            ? (3.2 + 2.0 * fabs(sin(ac->roll_rad)) + 0.12 * rng_normal())
            : (2.0 + 3.5 * fabs(sin(ac->roll_rad)) + 0.15 * rng_normal());

        /* Apply probe-level ADR faults */
        double ps_meas = ps_true;
        double pt_meas = pt_true;
        double aoa_meas = aoa_true;

        if (ac->fault_mask & SIM_FLT_STATIC_BLOCK) {
            if (ac->frozen_ps_pa <= 0.0) ac->frozen_ps_pa = ps_true;
            ps_meas = ac->frozen_ps_pa;
        }
        if (ac->fault_mask & SIM_FLT_PITOT_TRAPPED) {
            if (ac->frozen_pt_pa <= 0.0) ac->frozen_pt_pa = pt_true;
            pt_meas = ac->frozen_pt_pa;
        }
        if (ac->fault_mask & SIM_FLT_PITOT_ICE) {
            pt_meas = ps_meas - 450.0;
        }
        if (ac->fault_mask & SIM_FLT_AOA_JAM) {
            if (ac->frozen_aoa_deg <= 0.0) ac->frozen_aoa_deg = 21.5;
            aoa_meas = ac->frozen_aoa_deg;
        }

        /* RVSM-grade air data transducer noise scales proportionally with ambient pressure */
        double ps_noise = 0.15 + 0.00003 * ps_meas;
        double pt_noise = 0.30 + 0.00005 * pt_meas;
        uint32_t probe_flags = ADC_HAS_STATIC_P | ADC_HAS_TOTAL_P | ADC_HAS_AOA;
        if ((ac->fault_mask & SIM_FLT_TAT_FAULT) == 0) {
            probe_flags |= ADC_HAS_TAT;
        }

        ADC_ProbeSample probe = {
            .timestamp_us = t_us,
            .valid_flags = probe_flags,
            .static_pressure_pa = ps_meas + ps_noise * rng_normal(),
            .total_pressure_pa  = pt_meas + pt_noise * rng_normal(),
            .tat_k   = tat_true + 0.04 * rng_normal(),
            .aoa_deg = aoa_meas
        };
        (void)adc_feed_probe(&ac->adc, &probe);
    }
}

static void pack_telemetry(void) {
    for (int i = 0; i < g_fleet_count; ++i) {
        const SimAircraft *ac = &g_fleet[i];
        double *row = &g_telemetry[i * SIM_STRIDE_DOUBLES];

        IRU_Output iru_out = {};
        ADC_Output adc_out = {};
        Wind_Result wind_out = {};
        (void)iru_get_output(&ac->iru, &iru_out);
        (void)adc_get_output(&ac->adc, &adc_out);
        if (wind_compute_from_adiru(&iru_out, &adc_out, &wind_out) != IRU_OK) {
            wind_out = (Wind_Result){};
        }

        double true_lat = ac->lat_rad * RAD2DEG;
        double true_lon = ac->lon_rad * RAD2DEG;
        double pos_err  = VincentyInvDistance(true_lat, true_lon, iru_out.lat_deg, iru_out.lon_deg);

        double progress = 0.0;
        if (ac->cycle_duration_s > 0.0) {
            double t_rel = g_sim_time_s - ac->init_time_s;
            progress = fmod(t_rel / ac->cycle_duration_s, 1.0);
            if (progress < 0.0) progress += 1.0;
        }

        row[0]  = (double)ac->route_type;
        row[1]  = ac->is_mems ? 1.0 : 0.0;
        row[2]  = true_lat;
        row[3]  = true_lon;
        row[4]  = ac->alt_m;
        row[5]  = ac->roll_rad * RAD2DEG;
        row[6]  = ac->pitch_rad * RAD2DEG;
        row[7]  = geo_wrap_deg_360((ac->hdg_rad + ac->crab_rad) * RAD2DEG);
        row[8]  = ac->vh_mps;
        row[9]  = ac->last_true_tas;
        row[10] = ac->last_true_wind_spd;
        row[11] = ac->last_true_wind_dir;

        row[12] = iru_out.lat_deg;
        row[13] = iru_out.lon_deg;
        row[14] = iru_out.alt_m;
        row[15] = iru_out.roll_deg;
        row[16] = iru_out.pitch_deg;
        row[17] = iru_out.heading_true_deg;
        row[18] = iru_out.heading_mag_deg;
        row[19] = iru_out.ground_speed_mps;
        row[20] = iru_out.vertical_speed_mps;
        row[21] = iru_out.track_true_deg;
        row[22] = pos_err;
        row[23] = (double)iru_out.status;
        row[24] = (double)iru_out.mag_boz;
        row[25] = iru_out.pos_h_sigma_m;
        row[26] = iru_out.gyro_bias[0];
        row[27] = iru_out.gyro_bias[1];
        row[28] = iru_out.gyro_bias[2];

        row[29] = adc_out.pressure_altitude_m;
        row[30] = adc_out.baro_altitude_m;
        row[31] = adc_out.vertical_speed_mps;
        row[32] = adc_out.mach;
        row[33] = adc_out.cas_mps;
        row[34] = adc_out.eas_mps;
        row[35] = adc_out.tas_mps;
        row[36] = adc_out.cas_rate_mps2;
        row[37] = adc_out.sat_k;
        row[38] = adc_out.tat_k;
        row[39] = adc_out.aoa_deg;
        row[40] = adc_out.qnh_pa;
        row[41] = (double)adc_out.status;
        row[42] = (double)adc_out.valid_outputs;

        row[43] = wind_out.wind_speed_mps;
        row[44] = wind_out.wind_dir_true_deg;
        row[45] = wind_out.headwind_mps;
        row[46] = wind_out.crosswind_mps;
        row[47] = (double)ac->fault_mask;
        row[48] = progress;
        row[49] = (g_sim_time_s - ac->init_time_s) / ac->cycle_duration_s; /* Total laps completed */
        row[50] = (double)ac->aircraft_type;
    }
}

/* -------------------------------------------------------------------------- */
/* Exported WASM API                                                          */
/* -------------------------------------------------------------------------- */

SIM_EXPORT(sim_init)
void sim_init(uint32_t seed) {
    g_rng = (seed == 0) ? 0x9E37'79B9'7F4A'7C15ULL : ((uint64_t)seed * 6'364'136'223'846'793'005ULL + 1ULL);
    g_fleet_count = 0;
    g_sim_time_s = 0.0;

    /* 0: SR-71 Blackbird — High-altitude supersonic global patrol (FL800 / 24.4 km, Mach 3.20!) */
    add_aircraft(SIM_AC_SR71,    SIM_ROUTE_GREAT_CIRCLE,  35.0,  118.0, 24'400.0,  42.0, 945.0, false, 100.0, 0.0);

    /* 1-3: B777-300ER — Intercontinental & Polar Great Circle routes (FL380-FL390, M0.84-0.85) */
    add_aircraft(SIM_AC_B777,    SIM_ROUTE_GREAT_CIRCLE,  40.0,  116.4, 11'800.0,  48.0, 252.0, false, 100.0, 0.0);
    add_aircraft(SIM_AC_B777,    SIM_ROUTE_GREAT_CIRCLE,  51.5,   -0.5, 11'600.0,  14.0, 250.0, false, 100.0, 0.0);
    add_aircraft(SIM_AC_B777,    SIM_ROUTE_GREAT_CIRCLE, -33.9,  151.2, 11'900.0, 128.0, 254.0, false, 100.0, 0.0);

    /* 4-5: B737-800 — Domestic trunk climb/descent & regional holding (FL320-FL350, M0.72-0.78) */
    add_aircraft(SIM_AC_B737,    SIM_ROUTE_CLIMB_DESCENT, 31.2,  121.5,  8'500.0,  35.0, 228.0, false, 1'250.0, 2'300.0);
    add_aircraft(SIM_AC_B737,    SIM_ROUTE_ORBIT,         35.6,  139.8,  9'800.0, 210.0, 218.0, false, 160.0,   0.022);

    /* 6-7: King Air 350 — Cross-country turboprop & Arctic BOZ patrol (FL200-FL250, ~300 kt) */
    add_aircraft(SIM_AC_KINGAIR, SIM_ROUTE_CLIMB_DESCENT, 47.4,    8.5,  6'000.0,  95.0, 155.0, false, 1'050.0, 1'800.0);
    add_aircraft(SIM_AC_KINGAIR, SIM_ROUTE_ORBIT,         85.5, -108.0,  7'600.0,   0.0, 152.0, false, 140.0,   0.028);

    /* 8-9: Cessna 172 — Local airfield training Figure-8 & Orbit (3,600-4,000 ft, ~110 kt, MEMS) */
    add_aircraft(SIM_AC_C172,    SIM_ROUTE_FIGURE8,       34.0, -118.4,  1'200.0, 270.0,  58.0, true,  175.0,   2.4);
    add_aircraft(SIM_AC_C172,    SIM_ROUTE_ORBIT,          1.3,  103.9,  1'100.0, 135.0,  55.0, true,  120.0,   0.052);

    for (int i = 0; i < g_fleet_count; ++i) {
        g_fleet[i].adc_accum_s = 1.0;
        g_fleet[i].gnss_accum_s = 1.0;
        step_aircraft(&g_fleet[i], PHYS_DT, 20'000ULL);
    }
    g_sim_time_s = PHYS_DT;
    pack_telemetry();
}

SIM_EXPORT(sim_step)
void sim_step(double sim_dt_s) {
    if (sim_dt_s <= 0.0 || !isfinite(sim_dt_s)) return;
    if (sim_dt_s > 8.0) sim_dt_s = 8.0;

    int steps = (int)(sim_dt_s / PHYS_DT);
    if (steps < 1) steps = 1;
    double dt = sim_dt_s / (double)steps;

    for (int s = 0; s < steps; ++s) {
        g_sim_time_s += dt;
        uint64_t t_us = (uint64_t)(g_sim_time_s * 1'000'000.0);
        for (int i = 0; i < g_fleet_count; ++i) {
            if (g_fleet[i].active) {
                step_aircraft(&g_fleet[i], dt, t_us);
            }
        }
    }
    pack_telemetry();
}

/* Sample one complete closed planned route loop for aircraft idx into g_route_buf (lat, lon, alt) */
SIM_EXPORT(sim_sample_route)
int sim_sample_route(int idx, int num_pts) {
    if (idx < 0 || idx >= g_fleet_count) return 0;
    if (num_pts < 16) num_pts = 16;
    if (num_pts > SIM_MAX_ROUTE_PTS) num_pts = SIM_MAX_ROUTE_PTS;

    const SimAircraft *ac = &g_fleet[idx];
    if (ac->route_type == SIM_ROUTE_GREAT_CIRCLE) {
        double total_t = ac->cycle_duration_s;
        for (int p = 0; p < num_pts; ++p) {
            double lat_p = 0.0, lon_p = 0.0;
            eval_great_circle_state(ac, (total_t * (double)p) / (double)num_pts,
                                    &lat_p, &lon_p, nullptr, nullptr);
            g_route_buf[p * 3 + 0] = lat_p * RAD2DEG;
            g_route_buf[p * 3 + 1] = lon_p * RAD2DEG;
            g_route_buf[p * 3 + 2] = ac->init_alt_m;
        }
        return num_pts;
    }

    double lat = ac->init_lat_rad;
    double lon = ac->init_lon_rad;
    double alt = ac->init_alt_m;
    double hdg = ac->init_hdg_rad;
    double total_t = ac->cycle_duration_s;

    double seg_dt = total_t / (double)num_pts;
    int substeps = (ac->route_type == SIM_ROUTE_GREAT_CIRCLE) ? 8 : 12;
    double dt = seg_dt / (double)substeps;
    double t = 0.0;

    for (int p = 0; p < num_pts; ++p) {
        g_route_buf[p * 3 + 0] = lat * RAD2DEG;
        g_route_buf[p * 3 + 1] = lon * RAD2DEG;
        g_route_buf[p * 3 + 2] = alt;

        for (int s = 0; s < substeps; ++s) {
            double rm, rn;
            geo_wgs84_radii(lat, &rm, &rn);
            double cos_lat = cos(lat);
            if (fabs(cos_lat) < 1.0e-5) cos_lat = (cos_lat >= 0.0) ? 1.0e-5 : -1.0e-5;

            double vh, vh_dot, vd, vd_dot, yaw_rate;
            eval_route_kinematics_at(ac->route_type, ac->base_speed_mps, ac->route_period_s,
                                     ac->route_amp, ac->route_phase,
                                     lat, alt, hdg, t,
                                     &vh, &vh_dot, &vd, &vd_dot, &yaw_rate);
            double hdg_mid = hdg + 0.5 * yaw_rate * dt;
            double vn = vh * cos(hdg_mid);
            double ve = vh * sin(hdg_mid);
            hdg = geo_wrap_rad_2pi(hdg + yaw_rate * dt);
            alt -= vd * dt;
            if (alt < 300.0) alt = 300.0;
            lat += vn / (rm + alt) * dt;
            if (lat >  89.5 * DEG2RAD) lat =  89.5 * DEG2RAD;
            if (lat < -89.5 * DEG2RAD) lat = -89.5 * DEG2RAD;
            lon = geo_wrap_rad_pi(lon + ve / ((rn + alt) * cos_lat) * dt);
            t += dt;
        }
    }
    return num_pts;
}

SIM_EXPORT(sim_get_route_ptr)
double *sim_get_route_ptr(void) {
    return g_route_buf;
}

SIM_EXPORT(sim_spawn_aircraft)
int sim_spawn_aircraft(int aircraft_type, int route_type) {
    if (g_fleet_count >= SIM_MAX_AIRCRAFT) return -1;
    if (aircraft_type < 0 || aircraft_type > 4) {
        aircraft_type = (int)(rng_uniform() * 5.0) % 5;
    }
    SimAircraftType ac_type = (SimAircraftType)aircraft_type;

    /* Auto-select natural mission route for each aircraft class when route_type < 0 */
    if (route_type < 0 || route_type > 3) {
        switch (ac_type) {
            case SIM_AC_C172:
                route_type = (rng_uniform() < 0.55) ? SIM_ROUTE_FIGURE8 : SIM_ROUTE_ORBIT;
                break;
            case SIM_AC_KINGAIR:
                route_type = (rng_uniform() < 0.65) ? SIM_ROUTE_CLIMB_DESCENT : SIM_ROUTE_ORBIT;
                break;
            case SIM_AC_B737:
                route_type = (rng_uniform() < 0.55) ? SIM_ROUTE_CLIMB_DESCENT : SIM_ROUTE_GREAT_CIRCLE;
                break;
            case SIM_AC_B777:
            case SIM_AC_SR71:
            default:
                route_type = SIM_ROUTE_GREAT_CIRCLE;
                break;
        }
    }

    double lat = (rng_uniform() * 120.0) - 60.0;
    double lon = (rng_uniform() * 360.0) - 180.0;
    double hdg = rng_uniform() * 360.0;
    bool is_mems = false;
    double alt = 10'000.0, spd = 230.0, period = 200.0, amp = 0.025;

    switch (ac_type) {
        case SIM_AC_C172:
            is_mems = true;
            alt = 1'050.0 + rng_uniform() * 450.0;
            spd = 54.0 + rng_uniform() * 8.0;
            if (route_type == SIM_ROUTE_FIGURE8) {
                period = 165.0 + rng_uniform() * 35.0;
                amp = 2.4;
            } else if (route_type == SIM_ROUTE_CLIMB_DESCENT) {
                alt = 1'600.0;
                period = 600.0 + rng_uniform() * 180.0;
                amp = 650.0;
            } else if (route_type == SIM_ROUTE_ORBIT) {
                period = 120.0;
                amp = 0.048 + rng_uniform() * 0.014;
            }
            break;

        case SIM_AC_KINGAIR:
            is_mems = (rng_uniform() > 0.75);
            alt = 6'400.0 + rng_uniform() * 1'500.0;
            spd = 148.0 + rng_uniform() * 14.0;
            if (route_type == SIM_ROUTE_FIGURE8) {
                period = 230.0 + rng_uniform() * 50.0;
                amp = 5.5;
            } else if (route_type == SIM_ROUTE_CLIMB_DESCENT) {
                alt = 6'000.0;
                period = 980.0 + rng_uniform() * 240.0;
                amp = 1'800.0;
            } else if (route_type == SIM_ROUTE_ORBIT) {
                period = 140.0;
                amp = 0.026 + rng_uniform() * 0.008;
            }
            break;

        case SIM_AC_B737:
            is_mems = false;
            alt = 10'000.0 + rng_uniform() * 1'100.0;
            spd = 222.0 + rng_uniform() * 16.0;
            if (route_type == SIM_ROUTE_FIGURE8) {
                period = 320.0 + rng_uniform() * 60.0;
                amp = 7.5;
            } else if (route_type == SIM_ROUTE_CLIMB_DESCENT) {
                alt = 8'400.0;
                period = 1'200.0 + rng_uniform() * 260.0;
                amp = 2'400.0;
            } else if (route_type == SIM_ROUTE_ORBIT) {
                period = 165.0;
                amp = 0.020 + rng_uniform() * 0.006;
            }
            break;

        case SIM_AC_B777:
            is_mems = false;
            alt = 11'300.0 + rng_uniform() * 1'000.0;
            spd = 246.0 + rng_uniform() * 14.0;
            if (route_type == SIM_ROUTE_FIGURE8) {
                period = 380.0 + rng_uniform() * 60.0;
                amp = 8.0;
            } else if (route_type == SIM_ROUTE_CLIMB_DESCENT) {
                alt = 9'500.0;
                period = 1'400.0 + rng_uniform() * 280.0;
                amp = 2'600.0;
            } else if (route_type == SIM_ROUTE_ORBIT) {
                period = 190.0;
                amp = 0.017 + rng_uniform() * 0.005;
            }
            break;

        case SIM_AC_SR71:
            is_mems = false;
            alt = 23'800.0 + rng_uniform() * 1'200.0;
            spd = 930.0 + rng_uniform() * 30.0; /* ~Mach 3.15 - 3.25 */
            if (route_type == SIM_ROUTE_FIGURE8) {
                period = 960.0 + rng_uniform() * 140.0; /* Wide stratospheric Mach 3 Figure-8 */
                amp = 15.0;
            } else if (route_type == SIM_ROUTE_CLIMB_DESCENT) {
                alt = 21'500.0;
                period = 1'800.0 + rng_uniform() * 300.0;
                amp = 3'500.0;
            } else if (route_type == SIM_ROUTE_ORBIT) {
                period = 520.0;
                amp = 0.007 + rng_uniform() * 0.002; /* ~135 km stratospheric turning radius */
            }
            break;
    }

    int idx = add_aircraft(ac_type, (SimRouteType)route_type, lat, lon, alt, hdg, spd, is_mems, period, amp);
    if (idx >= 0) {
        g_fleet[idx].adc_accum_s = 1.0;
        g_fleet[idx].gnss_accum_s = 1.0;
        step_aircraft(&g_fleet[idx], PHYS_DT, (uint64_t)(g_sim_time_s * 1'000'000.0));
        pack_telemetry();
    }
    return idx;
}

SIM_EXPORT(sim_spawn_random)
int sim_spawn_random(int route_type) {
    int ac_type = SIM_AC_B737;
    if (route_type == SIM_ROUTE_FIGURE8) ac_type = SIM_AC_C172;
    else if (route_type == SIM_ROUTE_CLIMB_DESCENT) ac_type = SIM_AC_KINGAIR;
    else if (route_type == SIM_ROUTE_ORBIT) ac_type = SIM_AC_C172;
    else if (route_type == SIM_ROUTE_GREAT_CIRCLE) ac_type = (rng_uniform() < 0.35) ? SIM_AC_SR71 : SIM_AC_B777;
    return sim_spawn_aircraft(ac_type, route_type);
}

SIM_EXPORT(sim_set_fault)
void sim_set_fault(int idx, int fault_type, int enabled) {
    if (idx < 0 || idx >= g_fleet_count) return;
    if (fault_type < 0 || fault_type > 10) return;
    SimAircraft *ac = &g_fleet[idx];
    uint32_t bit = (1u << (uint32_t)fault_type);
    if (enabled != 0) {
        ac->fault_mask |= bit;
        if (bit == SIM_FLT_STATIC_BLOCK) {
            double ps, sat;
            isa_atmosphere(ac->alt_m, &ps, &sat);
            ac->frozen_ps_pa = ps;
        } else if (bit == SIM_FLT_PITOT_TRAPPED) {
            ac->frozen_pt_pa = ac->adc.total_pressure_pa;
        } else if (bit == SIM_FLT_AOA_JAM) {
            ac->frozen_aoa_deg = 21.5;
        }
    } else {
        ac->fault_mask &= ~bit;
        if (bit == SIM_FLT_STATIC_BLOCK) ac->frozen_ps_pa = 0.0;
        else if (bit == SIM_FLT_PITOT_TRAPPED) ac->frozen_pt_pa = 0.0;
        else if (bit == SIM_FLT_AOA_JAM) ac->frozen_aoa_deg = 0.0;
        else if (bit == SIM_FLT_GPS_RAMP) ac->spoof_ramp_m = 0.0;
    }
    pack_telemetry();
}

SIM_EXPORT(sim_set_qnh)
void sim_set_qnh(int idx, double qnh_pa) {
    if (idx < 0 || idx >= g_fleet_count) return;
    (void)adc_set_qnh(&g_fleet[idx].adc, qnh_pa);
    pack_telemetry();
}

SIM_EXPORT(sim_set_imu_grade)
void sim_set_imu_grade(int idx, int is_mems) {
    if (idx < 0 || idx >= g_fleet_count) return;
    g_fleet[idx].is_mems = (is_mems != 0);
    init_aircraft_adiru(&g_fleet[idx]);
    pack_telemetry();
}

SIM_EXPORT(sim_get_count)
int sim_get_count(void) {
    return g_fleet_count;
}

SIM_EXPORT(sim_get_stride)
int sim_get_stride(void) {
    return SIM_STRIDE_DOUBLES;
}

SIM_EXPORT(sim_get_time_s)
double sim_get_time_s(void) {
    return g_sim_time_s;
}

SIM_EXPORT(sim_get_telemetry_ptr)
double *sim_get_telemetry_ptr(void) {
    return g_telemetry;
}
