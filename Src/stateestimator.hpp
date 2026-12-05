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
#include "stream.hpp"

class StateEstimator {

private:
  ESKF &eskf;
  static constexpr uint32_t ESKF_TIME_BUDGET = 2000; // us
  uint32_t eskf_epoch = 0;
  static constexpr uint32_t ESKF_DELAY =
      40000; // us. Adjust as we use GPS or not

  const Stream<ImuData, 256> &imu_stream;
  uint32_t eskf_imu_seq = 0;

  const Stream<MTF02Data, 16> &flow_stream;
  uint32_t eskf_flow_seq = 0;

  /// invariant: timestamp eskf.nominal is currently at (0 = not started)
  uint32_t last_eskf_imu_timestamp = 0;

  /// output predictor bookkeeping. Invariants:
  ///   pred_imu_seq  = next imu sample NOT yet integrated into latest_state
  ///   pred_last_ts  = timestamp latest_state is currently at (0 = not started)
  uint32_t pred_imu_seq = 0;
  uint32_t pred_last_ts = 0;
  /// set by step_eskf when a correction changed eskf.nominal
  bool pred_rewind_pending = false;

public:
  explicit StateEstimator(ESKF &eskf_, const Stream<ImuData, 256> &imu_stream_,
                          const Stream<MTF02Data, 16> &flow_stream_)
      : eskf(eskf_), imu_stream(imu_stream_), flow_stream(flow_stream_) {}

  /// forward-integrated state, about ESKF_DELAY us ahead of eskf nominal
  NominalState latest_state;

  /// newest raw imu sample (for rate control). false if none yet.
  bool newest_imu(ImuData &out) const {
    if (imu_stream.empty()) {
      return false;
    }
    out = imu_stream.at(imu_stream.newest());
    return true;
  }

  /// call after anything outside step_eskf modifies eskf.nominal
  /// (e.g. reset_zero_vxy), so latest_state rebuilds from it
  void request_rewind() { pred_rewind_pending = true; }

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
        eskf.correct_flow(flow_sample.data.payload);
        eskf.correct_range(flow_sample.data.payload);

        /// predictor must rebuild from the corrected delayed state.
        /// Only flagged here: several corrections in one call -> one replay
        pred_rewind_pending = true;
        eskf_flow_seq += 1;
      }
      // add other measurements here

      /// otherwise propagate
      eskf.propagate(imu_sample);
      last_eskf_imu_timestamp = imu_sample.timestamp;
      eskf_imu_seq += 1;
    }
  }

  /// Output predictor: keeps latest_state at the newest imu sample.
  /// Call every loop, after step_eskf().
  ///  - normally: integrates only the imu samples that arrived since last call
  ///  - after a correction: rewinds to the delayed eskf state and replays
  ///    (~ESKF_DELAY worth of samples, not time-budgeted on purpose)
  void step_predictor() {
    /// rewind if eskf was corrected, or if the samples we still needed
    /// were overwritten (we can't continue from a gap, rebuild instead)
    if (pred_rewind_pending || pred_imu_seq < imu_stream.oldest()) {
      latest_state = eskf.nominal;
      pred_imu_seq = eskf_imu_seq;
      pred_last_ts = last_eskf_imu_timestamp;
      pred_rewind_pending = false;
    }

    while (imu_stream.valid(pred_imu_seq)) {
      const ImuData &imudata = imu_stream.at(pred_imu_seq);
      pred_imu_seq += 1;

      /// boot: no time anchor yet, mirror ESKF::propagate and just anchor
      if (pred_last_ts == 0) {
        pred_last_ts = imudata.timestamp;
        continue;
      }

      uint32_t dt_us = imudata.timestamp - pred_last_ts;
      pred_last_ts = imudata.timestamp;
      if (dt_us == 0) {
        continue; // duplicate timestamp, nothing to integrate
      }
      // same dynamics as the eskf mean, by construction
      integrate_nominal(latest_state, imudata, dt_us * 1e-6f);
    }
  }
};
