//===-- OpenADIRU/IRU.h -  Inertial Reference Unit definition -*-  C17  -*-===//
//
// Part of the OpenADIRU Project, under the GPLv3
// See https://www.gnu.org/licenses/gpl-3.0.en.html#license-text for license information.
//
//===----------------------------------------------------------------------===//
///
/// This file contains the declaration of the Inertial Reference Unit.
/// It receive air data from GPS, magnetic sensor, and gyro systems.
/// some chips like MPU6050 already have mature Attitude solution.
//===----------------------------------------------------------------------===//

#pragma once

#include "magnetic_data.h"
#include <math.h>
#include <time.h>
extern double LONGITUDE_INERTIAL;
extern double LONGITUDE_GPS;
extern double LATITUDE_INERTIAL;
extern double LATITUDE_GPS;
extern double HEADING_MAGNETIC;
extern double HEADING_TRUE;
extern double GROUND_SPEED;
extern double WIND_SPEED;
extern double WIND_MAGNETIC;
extern double WIND_TRUE;
extern "C" {
    /// <summary>
    /// In modern aircraft. Initialize usually take about 2min to collect enough data.
    /// Use statistics to get a relatively accurate location and heading.
    /// </summary>
    /// <param name="longitude">in degree</param>
    /// <param name="latitude">in degree</param>
    /// <param name="magnetic_heading">in degree</param>
    void initialize_IRU(double longitude, double latitude, double magnetic_heading);

    /// <summary>
    /// Calculate True heading using World Magnetic Model 2023
    /// </summary>
    /// <param name="longitude">in degree</param>
    /// <param name="latitude">in degree</param>
    /// <param name="magnetic_heading">in degree</param>
    double get_true_heading(double longitude, double latitude, double magnetic_heading);

    /// <summary>
    /// Get blackout zone of WMM
    /// </summary>
    /// <param name="longitude">in degree</param>
    /// <param name="latitude">in degree</param>
    /// <returns>Blackout zone enum</returns>
    //BLACKOUT_ZONE get_BOZ(double longitude, double latitude);

    double get_magnetic_offset(double longitude, double latitude);

    void update_inertial(double accel_x, double accel_y, double accel_z);

    void update_GPS_location(double longitude, double latitude);
}
