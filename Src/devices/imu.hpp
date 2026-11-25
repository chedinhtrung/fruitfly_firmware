#ifndef IMU_H
#define IMU_H

#include "abstract_imu_driver.hpp"
#include "fc_math.hpp"
#include "shared_types.hpp"

class ImuDevice {
private:
  bool calibrate();
  Vec3 remapAndSign(const Vec3 &sensor_frame) const;

  static constexpr int IMU_MAP_X_SRC = 0;
  static constexpr int IMU_MAP_X_SIGN = 1;
  static constexpr int IMU_MAP_Y_SRC = 1;
  static constexpr int IMU_MAP_Y_SIGN = 1;
  static constexpr int IMU_MAP_Z_SRC = 2;
  static constexpr int IMU_MAP_Z_SIGN = 1;
  
  Vec3 gyro_bias = {0, 0, 0};
  Vec3 accel_bias = {0, 0, 0};

  ImuDriver &driver_;

public:
  ImuDevice(ImuDriver &driver);
  bool read(ImuData &out);
};

#endif