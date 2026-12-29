#ifndef IMU_H
#define IMU_H

#include "abstract_drivers.hpp"
#include "fc_math.hpp"
#include "shared_types.hpp"
#include "masterclock.h"
#include "stream.hpp"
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
  Vec3 accel_bias = {0, 0, -0.035};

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

/// average `count` imu samples starting at seq number `first`.
/// false if any of them is not in the stream (not arrived yet / overwritten)
template <uint32_t N>
bool average(const Stream<ImuData, N> &s, uint32_t first, uint32_t count,
             ImuData &out) {
  if (count == 0 || !s.valid(first) || !s.valid(first + count - 1)) {
    return false;
  }
  const uint32_t t0 = s.at(first).timestamp;
  Vec3 accel{}, gyro{};
  uint32_t dt_sum = 0; // relative to t0, so it can't overflow
  for (uint32_t i = 0; i < count; ++i) {
    const ImuData &d = s.at(first + i);
    accel += d.accel;
    gyro += d.gyro;
    dt_sum += d.timestamp - t0;
  }
  const float k = 1.0f / count;
  out = ImuData{accel * k, gyro * k, t0 + dt_sum / count};
  return true;
}

/// A downsampler downsamples the input stream by 
/// averaging every WINDOW samples 
template <uint32_t WINDOW, uint32_t NOut> class ImuDownsampler {

private:
  uint32_t seq = 0; // first input sample of the next window
  Stream<ImuData, NOut> out_;

public:
  /// consume all complete windows; leftover samples wait for the next call
  template <uint32_t NIn> void update(const Stream<ImuData, NIn> &in) {
    if (seq < in.oldest()) {
      seq = in.oldest(); 
    }
    ImuData avg;
    while (average(in, seq, WINDOW, avg)) {
      out_.push(avg);
      seq += WINDOW; // jump a whole window, not 1
    }
  }

  const Stream<ImuData, NOut> &stream() const { return out_; }
};

#endif
