#pragma once

enum BLACKOUT_ZONE {
    NORMAL,
    CAUTION,
    UNRELIABLE
};

struct magnetic_point {
    double longitude;
    double latitude;
    double contour;
    enum BLACKOUT_ZONE boz;
};

extern struct magnetic_point magnetic_data[];