#include "IRU.h"

double LONGITUDE_INERTIAL;
double LONGITUDE_GPS;
double LATITUDE_INERTIAL;
double LATITUDE_GPS;
double HEADING_MAGNETIC;
double HEADING_TRUE;
double TRACK_MAGNETIC;
double TRACK_TRUE;
double GROUND_SPEED;
double WIND_SPEED;
double WIND_MAGNETIC;
double WIND_TRUE;
time_t TIME_INIT;
time_t TIME_LAST_UPDATE;
time_t TIME_STAMP;

void initialize_IRU(double longitude, double latitude, double heading_magnetic)
{
    LONGITUDE_INERTIAL = longitude;
    LATITUDE_INERTIAL = latitude;
    HEADING_MAGNETIC = heading_magnetic;
    HEADING_TRUE = get_true_heading(longitude, latitude, heading_magnetic);
    GROUND_SPEED = 0;
    WIND_SPEED = 0;
    WIND_MAGNETIC = 0;
    WIND_TRUE = 0;
    time(&TIME_STAMP);
    TIME_INIT = TIME_STAMP;
}

double get_true_heading(double longitude, double latitude, double heading_magnetic)
{
    double magnetic_offset = get_magnetic_offset(longitude, latitude);
    double true_heading = fmod((heading_magnetic - magnetic_offset) + 720, 360);
    return true_heading;
}

double get_magnetic_heading(double longitude, double latitude, double heading_true)
{
    double magnetic_offset = get_magnetic_offset(longitude, latitude);
    double magnetic_heading = fmod((heading_true + magnetic_offset) + 720, 360);
    return magnetic_heading;
}

BLACKOUT_ZONE get_BOZ(double longitude, double latitude) {
    double xfloor = floor(longitude + 180);
    double yfloor = floor(latitude + 90);
    double dx = longitude + 180 - xfloor;
    double dy = latitude + 90 - yfloor;

    int index = (int)(xfloor + 361 * yfloor);
    // left bottom
    struct magnetic_point q11 = magnetic_data[index];
    // right bottom
    struct magnetic_point q21 = magnetic_data[index + 1];

    index = (int)(xfloor + 361 * (yfloor + 1));
    // left top
    struct magnetic_point q12 = magnetic_data[index];
    // right top
    struct magnetic_point q22 = magnetic_data[index + 1];

    if (q11.boz == UNRELIABLE || q21.boz == UNRELIABLE || q12.boz == UNRELIABLE || q22.boz == UNRELIABLE) {
        return UNRELIABLE;
    }

    if (q11.boz == CAUTION || q21.boz == CAUTION || q12.boz == CAUTION || q22.boz == CAUTION) {
        return CAUTION;
    }

    return NORMAL;
}

double get_magnetic_offset(double longitude, double latitude)
{
    double xfloor = floor(longitude + 180);
    double yfloor = floor(latitude + 90);
    double dx = longitude + 180 - xfloor;
    double dy = latitude + 90 - yfloor;

    int index = (int)(xfloor + 361 * yfloor);
    // left bottom
    struct magnetic_point q11 = magnetic_data[index];
    // right bottom
    struct magnetic_point q21 = magnetic_data[index + 1];

    index = (int)(xfloor + 361 * (yfloor + 1));
    // left top
    struct magnetic_point q12 = magnetic_data[index];
    // right top
    struct magnetic_point q22 = magnetic_data[index + 1];

    // Bilinear Interpolation
    double interpolated = (1 - dx) * (1 - dy) * q11.contour +
        dx * (1 - dy) * q21.contour +
        (1 - dx) * dy * q12.contour +
        dx * dy * q22.contour;

    return interpolated;
}

void update_inertial(double accel_x, double accel_y, double accel_z)
{
    time(&TIME_STAMP);
    time_t delta_t = TIME_STAMP - TIME_LAST_UPDATE;
}