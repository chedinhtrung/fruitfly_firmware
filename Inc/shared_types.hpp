#ifndef SHARED_TYPES 
#define SHARED_TYPES 

#include <cstdint>
#include "fc_math.hpp"

struct ImuData {
    /// accel reading in g
    Vec3 accel;
    /// gyro reading in dps
    Vec3 gyro;
    int32_t timestamp;
};

struct Vec3i16 {
    int16_t x = 0; 
    int16_t y = 0;
    int16_t z = 0;
};

struct RawImuData {
    Vec3i16 accel; 
    Vec3i16 gyro;
    int32_t timestamp;
};

#endif