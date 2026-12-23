#ifndef SHARED_TYPES 
#define SHARED_TYPES 

#include <cstdint>
#include "fc_math.hpp"

struct ImuData {
    /// accel reading in g
    Vec3 accel;
    /// gyro reading in dps
    Vec3 gyro;
    uint32_t timestamp;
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


struct __attribute__((packed))  MTF02Payload {
    uint32_t time_ms = 0;
    uint32_t dist_mm = 0;
    uint8_t dist_strength = 0;
    uint8_t dist_precision = 0;
    uint8_t dist_status = 0;
    uint8_t resv_1 = 0;
    int16_t flow_x = 0;
    int16_t flow_y = 0;
    uint8_t flow_quality = 0;
    uint8_t flow_status = 0;
    uint16_t resv_2 = 0;
};

static_assert(sizeof(MTF02Payload) == 20);

struct __attribute__((packed))  MTF02Frame {
    uint8_t stx_ = 0;
    uint8_t dev_id_ = 0;
    uint8_t sys_id_ = 0;
    uint8_t msg_id_ = 0;
    uint8_t seq_ = 0;
    uint8_t len_ = 0;
    MTF02Payload payload;
    uint8_t checksum_ = 0;
};

static_assert(sizeof(MTF02Frame) == sizeof(MTF02Payload) + 7);

struct MTF02Data{
    MTF02Frame data; 
    uint32_t timestamp;
};

struct BaroData {
    float temp_c = 0.0f;
    float pres_pa = 0.0f;
    float altitude_m = 0.0f;
    uint32_t timestamp;
};

/// Raw receiver channels in microseconds, as they come off the wire.
struct PPMCommand
{
    float C1 = 1500.0f;
    float C2 = 1500.0f;
    float C3 = 1000.0f;
    float C4 = 1500.0f;
    float C5 = 1000.0f;
    float C6 = 1000.0f;
    float C7 = 1000.0f;
    float C8 = 1000.0f;
    float C9 = 1000.0f;
    float C10 = 1000.0f;
    uint32_t timestamp;
};

/// Pilot command for atti mode.
struct RPYCmd
{
    float roll = 0.0f;     // deg
    float pitch = 0.0f;    // deg
    float yaw_rate = 0.0f; // deg/s
    float throttle = 0.0f; // 0..1
};

/// Pilot command for loiter mode (velocity with position lock).
struct LoiterCmd
{
    /// m/s, x = forward, y = right, z = down. Yaw-aligned, not earth frame:
    /// rotate by yaw before using as SetPoint::vd.
    Vec3 v_heading;
    float yaw_rate = 0.0f; // deg/s
};

struct __attribute__((packed)) IBusFrame
{
    uint8_t len;
    uint8_t command;
    uint16_t channels[14];
    uint16_t checksum;
    uint32_t timestamp;
};
static_assert(sizeof(IBusFrame) == 36);
static_assert(offsetof(IBusFrame, channels) == 2);
static_assert(offsetof(IBusFrame, checksum) == 30);

struct RPICommand
{
};

enum class RPiMessageType : uint8_t {
  ESKF_STATE = 0x01,
  LABELED_SCALAR = 0x02,
  LABELED_VEC3 = 0x03,
  STRING = 0x04,
  COMMAND = 0x05,
  RAW_IMU = 0x06
};

struct MotorThrust {
  float fl;
  float fr;
  float bl;
  float br;
};

#endif