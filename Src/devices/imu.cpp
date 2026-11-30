#include "imu.hpp"
#include "abstract_imu_driver.hpp"
#include "fc_math.hpp"
#include "shared_types.hpp"
#include "stm32f4xx_hal.h"

ImuDevice::ImuDevice(ImuDriver &driver) : driver_(driver) {
  // delay for 5s to settle, then calibrate
  HAL_Delay(5000);
  calibrate();
  HAL_Delay(500);
}

bool ImuDevice::read(ImuData &out) {

  RawImuData raw_;
  if (driver_.read(raw_)) {
    out.accel = Vec3{
        raw_.accel.x / driver_.lsb_per_g,
        raw_.accel.y / driver_.lsb_per_g,
        raw_.accel.z / driver_.lsb_per_g,
    };

    out.gyro = Vec3{
        raw_.gyro.x / driver_.lsb_per_g,
        raw_.gyro.y / driver_.lsb_per_g,
        raw_.gyro.z / driver_.lsb_per_g,
    };

    out.accel = remapAndSign(out.accel);
    out.gyro = remapAndSign(out.gyro);
    
    out.timestamp = raw_.timestamp;
    out.gyro -= gyro_bias;
    out.accel -= accel_bias;
    return true;
  };

  return false;
}

/// @brief remap and flip the sign of a vector from IMU frame to body frame (due
/// to IMU mounting pose)
/// @param sensor_frame vector measured by IMU in IMU frame
/// @return vector in body frame
Vec3 ImuDevice::remapAndSign(const Vec3 &sensor_frame) const {
  const float arr[3] = {sensor_frame.x, sensor_frame.y, sensor_frame.z};
  Vec3 body = {arr[IMU_MAP_X_SRC], arr[IMU_MAP_Y_SRC], arr[IMU_MAP_Z_SRC]};
  const Vec3 orientation_sign = {(float)IMU_MAP_X_SIGN, (float)IMU_MAP_Y_SIGN,
                                 (float)IMU_MAP_Z_SIGN};
  body *= orientation_sign;
  return body;
}

bool ImuDevice::calibrate() {
  constexpr int kSamples = 1000;
  gyro_bias = {0, 0, 0};

  /// empty the junk bytes at the start of the buffer
  RawImuData junk;
  while (!driver_.read(junk));

  Vec3 sum_gyro_dps{};
  int valid = 0;

  for (int i = 0; i < kSamples; ++i) {
    ImuData sample{};
    while (!read(sample)) {}

    sum_gyro_dps += Vec3{sample.gyro.x, sample.gyro.y, sample.gyro.z};
    ++valid;
    HAL_Delay(4);
  }

  if (valid == 0) {
    return false;
  }

  gyro_bias = (sum_gyro_dps * (1.0f / (float)valid)) * RAD_PER_DEG;
  return true;
}