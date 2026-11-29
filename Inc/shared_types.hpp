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
    uint8_t pad[3];
    uint8_t junk;
    Vec3i16 accel; 
    Vec3i16 gyro;
    uint32_t timestamp;
};

static_assert(sizeof(Vec3i16) == 6);
static_assert(offsetof(RawImuData, accel) == offsetof(RawImuData, junk) + 1);
static_assert(offsetof(RawImuData, gyro)  == offsetof(RawImuData, accel) + 6);
static_assert(sizeof(RawImuData) == 20);

#endif