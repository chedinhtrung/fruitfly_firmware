#pragma once
#include "eskf.hpp"
#include "imu.hpp"
#include "masterclock.h"
#include "mathutils.hpp"
#include "mtf02.hpp"
#include "optical_flow.hpp"
#include "shared_types.hpp"
#include <stdint.h>

/*
  TODO: timing with micros() and uint32 and TIM2 overflows in 71 minutes.
  For now no flight lasts that long
  But still a stupid issue to have
*/

/// rolling window
template <typename T, uint32_t N> class Stream {
  static_assert((N & (N - 1)) == 0, "N must be a power of two");
  T buf[N];
  uint32_t head = 0; // total pushes; next write goes to head % N
public:
  void push(const T &x) {
    buf[head & (N - 1)] = x;
    ++head;
  }
  bool empty() const { return head == 0; }

  /// returns the sequence number of the newest / oldest sample still in the
  /// buffer
  uint32_t newest() const { return head - 1; } // valid if !empty()
  uint32_t oldest() const {
    if (head > N) {
      return head - N;
    } else {
      return 0;
    }
  }
  /// a valid sequence number must be one that we can still access
  /// not beyond the head and not too old that it was overwritten
  bool valid(uint32_t seq) const { return seq >= oldest() && seq < head; }
  const T &at(uint32_t seq) const {
    return buf[seq & (N - 1)];
  } // caller checks valid()
};

template <typename DeviceT, typename DataT, uint32_t N>
void copy_to_stream(DeviceT &device, Stream<DataT, N> &stream) {
  // time budgeting
  constexpr uint32_t COPY_TIME_BUDGET = 1e2; // 100us
  DataT data;
  uint32_t start = micros();
  while (micros() - start < COPY_TIME_BUDGET && device.read(data)) {
    stream.push(data);
  }
}

/// takes a stream and return the sequence number of
/// the latest sample before a timestamp. out should be set to the starting
/// point
template <typename DataT, uint32_t N>
bool get_latest_before(const Stream<DataT, N> &s, const uint32_t timestamp,
                       uint32_t &out) {
  if (out < s.oldest()) {
    out = s.oldest();
  }
  if (!s.valid(out)) {
    return false;
  }
  if (s.at(out).timestamp > timestamp) {
    return false;
  }
  while (s.valid(out + 1) && s.at(out + 1).timestamp <= timestamp) {
    out += 1;
  }
  return true;
}

class StateEstimator {

private:
  Stream<ImuData, 256> imu_stream;
  uint32_t eskf_imu_seq = 0;
  ESKF &eskf;
  static constexpr uint32_t ESKF_TIME_BUDGET = 2000; // us
  uint32_t eskf_epoch = 0;
  static constexpr uint32_t ESKF_DELAY =
      40000; // us. Adjust as we use GPS or not

  Stream<MTF02Data, 16> flow_stream;
  uint32_t eskf_flow_seq = 0;

  uint32_t last_eskf_imu_timestamp = 0;
  uint32_t newest_imu_timestamp = 0;

public:
  explicit StateEstimator(ESKF &eskf_) : eskf(eskf_) {}

  /// forward-integrated state, about ESKF_DELAY us ahead of eskf nominal
  NominalState latest_state;

  void feed_imustream(ImuDevice &device) { copy_to_stream(device, imu_stream); }
  void feed_flowstream(OpticalFlow &device) {
    copy_to_stream(device, flow_stream);
  }

  void step_eskf() {
    eskf_epoch = micros();
    /// propagation lagged too much behind the writer, resync
    if (eskf_imu_seq < imu_stream.oldest()) {
      eskf_imu_seq = imu_stream.oldest();
    }

    /// propagate until hit time budget
    while (micros() - eskf_epoch < ESKF_TIME_BUDGET) {
      if (!imu_stream.valid(eskf_imu_seq)) {
        return; // no imu sample left
      }

      ImuData imu_sample = imu_stream.at(eskf_imu_seq);
      if (micros() - imu_sample.timestamp < ESKF_DELAY) {
        return; // imu still too young
      }

      /// for each measurement
      /// correct if they come before imu
      bool flow_due =
          get_latest_before(flow_stream, imu_sample.timestamp, eskf_flow_seq);
      if (flow_due) {
        MTF02Data flow_sample = flow_stream.at(eskf_flow_seq);
        eskf.correct_flow(flow_sample);
        eskf.correct_range(flow_sample);

        /// after correction event, replay the latest state
        replay_latest_state();
        eskf_flow_seq += 1;
      }
      // add other measurements here

      /// otherwise propagate
      eskf.propagate(imu_sample);
      last_eskf_imu_timestamp = imu_sample.timestamp;
      eskf_imu_seq += 1;
    }
  }

  /// after each correction event, latest state is
  /// re-propagated from the correction instance
  void replay_latest_state() {
    latest_state = eskf.nominal;
    uint32_t imu_seq = eskf_imu_seq;
    uint32_t r_last_imu_timestamp = last_eskf_imu_timestamp;
    if (r_last_imu_timestamp == 0) {
      return;
    }

    while (imu_stream.valid(imu_seq)) {

      ImuData imudata = imu_stream.at(imu_seq);
      float dt = (uint32_t)(imudata.timestamp - r_last_imu_timestamp) * 1e-6f;
      r_last_imu_timestamp = imudata.timestamp;
      if (dt < 0.5e-6f) {
        imu_seq += 1;
        continue;
      } // first sample does not count

      propagate_latest_state(imudata, dt);

      imu_seq += 1;
    }
  }

  void propagate_latest_state(const ImuData &imudata, float dt) {
    Vec3 gyro_u = imudata.gyro - latest_state.wb;
    Vec3 accel_u = imudata.accel * G_EARTH_MPS2 - latest_state.ab;

    Quaternion q = latest_state.q;

    Vec3 a_world = q * accel_u * q.T() + GRAVITY_EARTH;

    // Basic IMU sanity gate on raw accel norm in g.
    const float accel_norm_g = sqrtf(dot(imudata.accel, imudata.accel));

    bool accel_bad = accel_norm_g < 0.1f || accel_norm_g > 5.0f;

    // Clamp net world acceleration used for nominal integration.
    constexpr float MAX_PROP_ACCEL_MPS2 = 25.0f;
    float a_world_norm = sqrtf(dot(a_world, a_world));
    if (accel_bad || a_world_norm > MAX_PROP_ACCEL_MPS2) {
      if (a_world_norm > MAX_PROP_ACCEL_MPS2) {
        a_world *= MAX_PROP_ACCEL_MPS2 / a_world_norm;
      }
    }

    latest_state.p =
        latest_state.p + latest_state.v * dt + a_world * dt * dt * 0.5f;
    latest_state.v = latest_state.v + a_world * dt;
    latest_state.q = normalize(latest_state.q * qexp(gyro_u * dt));
  }
};
