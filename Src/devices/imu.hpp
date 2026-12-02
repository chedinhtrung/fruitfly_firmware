#ifndef IMU_H
#define IMU_H

#include "abstract_drivers.hpp"
#include "fc_math.hpp"
#include "shared_types.hpp"
#include "masterclock.h"
#include <stdint.h>

#define IMU_SAMPLE_RATE 1100 //Hz
constexpr float IMU_SAMPLE_T = 1.0f/IMU_SAMPLE_RATE * 1e6;

class ImuDevice {
private:
  bool calibrate();
  Vec3 remapAndSign(const Vec3 &sensor_frame) const;

  static constexpr int IMU_MAP_X_SRC = 0;
  static constexpr int IMU_MAP_X_SIGN = 1;
  static constexpr int IMU_MAP_Y_SRC = 1;
  static constexpr int IMU_MAP_Y_SIGN = -1;
  static constexpr int IMU_MAP_Z_SRC = 2;
  static constexpr int IMU_MAP_Z_SIGN = -1;
  
  Vec3 gyro_bias = {0, 0, 0};
  Vec3 accel_bias = {0, 0, 0.03};

  ImuDriver &driver_;
  uint32_t last_read = 0;

public:
  ImuDevice(ImuDriver &driver);
  bool read(ImuData &out);
  bool read(){
    uint32_t now = micros();
    if (time_abs_diff_us(last_read, now) > IMU_SAMPLE_T){
      last_read = now;
      data_valid = read(latest);
      return data_valid;
    }
    return false;
  }
  void refresh(){driver_.empty_buf();}
  ImuData latest;
  bool data_valid = false;
};

#endif