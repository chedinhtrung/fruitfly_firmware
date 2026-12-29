#ifndef MESSAGE_HELPERS_H
#define MESSAGE_HELPERS_H

/*

message packing and parsing interface to talk to ROS flight computer

this header file must be identical between Pi and MCU!

*/

#ifndef BUILT_ON_PI
#include "fc_math.hpp"
#include "shared_types.hpp"
#endif

#include <cstddef>
#include <cstdint>
#include <cstring>

#ifdef BUILT_ON_PI // Flight computer build script should define this flag
#define DEG_PER_RAD 57.295779f

struct Vec3 {
  float x, y, z;
};
struct Vec3i16 {
  int16_t x = 0;
  int16_t y = 0;
  int16_t z = 0;
};
struct Quaternion {
  float x, y, z, w;
};
struct NominalState {
  Vec3 p;
  Vec3 v;
  Quaternion q;
  Vec3 ab;
  Vec3 wb;
};

struct ImuData {
  /// accel reading in g
  Vec3 accel;
  /// gyro reading in rad/s
  Vec3 gyro;
  uint32_t timestamp;
};

struct SetPoint {
  Vec3 xd, vd, ad, b1d, dot_b1d;
  uint32_t timestamp;
};

struct TimeSyncPacket{
  uint32_t host_t_send; 
  uint32_t client_t_recv; 
  uint32_t client_t_send;
};

#else

#include "eskf.hpp"
#include "shared_types.hpp"

#endif

#include <math.h>

enum class RPiMessageType : uint8_t {
  UNKNOWN = 0x00,
  ESKF_STATE = 0x01,
  LABELED_SCALAR = 0x02,
  LABELED_VEC3 = 0x03,
  STRING = 0x04,
  COMMAND = 0x05,
  RAW_IMU = 0x06,
  TIMESYNC = 0x07,   // PTP-style time sync package
  TRAJECTORY = 0x08, // trajectory message from the computer
  VIO = 0x09         // VIO estimate from the computer
};

// both must use the same message headers
static_assert(sizeof(Vec3i16) == 6, "Vec3i16 wire layout changed");

constexpr uint8_t ESKF_STATE_PAYLOAD_VERSION = 1;

constexpr uint8_t RPI_MESSAGE_MAGIC = 0xAA;
constexpr uint8_t RPI_MAX_PAYLOAD_LEN = 255;
constexpr uint8_t RPI_MAX_LABEL_LEN = 32;

struct __attribute__((packed)) ESKFStatePayload {
  uint32_t timestamp_us = 0;

  float px_m = 0.0f;
  float py_m = 0.0f;
  float pz_m = 0.0f;

  int16_t vx_mmps = 0;
  int16_t vy_mmps = 0;
  int16_t vz_mmps = 0;

  int16_t qx_q15 = 0;
  int16_t qy_q15 = 0;
  int16_t qz_q15 = 0;
  int16_t qw_q15 = 0;

  int16_t abx_mmps2 = 0;
  int16_t aby_mmps2 = 0;
  int16_t abz_mmps2 = 0;

  int16_t wbx_uradps = 0;
  int16_t wby_uradps = 0;
  int16_t wbz_uradps = 0;

  float h_terrain_m = 0.0f;
};

struct __attribute__((packed)) IMUPayload {
  Vec3i16 accel;
  Vec3i16 gyro;
  uint32_t timestamp;
};

static_assert(sizeof(ESKFStatePayload) == 46,
              "ESKFStatePayload must stay tightly packed");

static_assert(sizeof(IMUPayload) == 16, "IMUPayload must stay tightly packed");

struct __attribute__((packed)) LabelledVec3Payload {
  int16_t x_mm = 0;
  int16_t y_mm = 0;
  int16_t z_mm = 0;
  char label[RPI_MAX_LABEL_LEN] = {0};
};

static_assert(sizeof(LabelledVec3Payload) == 38,
              "LabelledVec3Payload must stay tightly packed");

struct __attribute__((packed)) TrajectoryPayload {
  Vec3 xd;
  Vec3i16 vd, ad, b1d, dot_b1d;
  uint32_t timestamp;
};

static_assert(sizeof(TrajectoryPayload) == 40,
              "TrajectoryPayload must stay tightly packed");

// Quantization / dequantization to save bandwidth
inline int16_t quantize_to_int16_t(float value, float scale,
                                   int16_t min_value = INT16_MIN,
                                   int16_t max_value = INT16_MAX) {
  long scaled = lroundf(value * scale);
  if (scaled < (long)min_value) {
    return min_value;
  }
  if (scaled > (long)max_value) {
    return max_value;
  }
  return (int16_t)scaled;
}

inline Vec3i16 quantize_to_int16_t(Vec3 v, float scale) {
  return Vec3i16{quantize_to_int16_t(v.x, scale),
                 quantize_to_int16_t(v.y, scale),
                 quantize_to_int16_t(v.z, scale)};
}

inline float dequantize_int16_t(int16_t value, float scale) {
  return ((float)value) / scale;
}

inline Vec3 dequantize_int16_t(Vec3i16 v, float scale) {
  return Vec3{dequantize_int16_t(v.x, scale), dequantize_int16_t(v.y, scale),
              dequantize_int16_t(v.z, scale)};
}

// pack and unpack for each message type
// pack and unpack ESKF Nominal state
inline ESKFStatePayload pack(const NominalState &state, uint32_t timestamp_us,
                             float h_terrain_m) {
  ESKFStatePayload payload{};
  payload.timestamp_us = timestamp_us;

  payload.px_m = state.p.x;
  payload.py_m = state.p.y;
  payload.pz_m = state.p.z;

  // Velocity in mm/s gives +/-32.7 m/s range with 1 mm/s resolution
  payload.vx_mmps = quantize_to_int16_t(state.v.x, 1000.0f);
  payload.vy_mmps = quantize_to_int16_t(state.v.y, 1000.0f);
  payload.vz_mmps = quantize_to_int16_t(state.v.z, 1000.0f);

  // Quaternion
  payload.qx_q15 = quantize_to_int16_t(state.q.x, 32767.0f, -32767, 32767);
  payload.qy_q15 = quantize_to_int16_t(state.q.y, 32767.0f, -32767, 32767);
  payload.qz_q15 = quantize_to_int16_t(state.q.z, 32767.0f, -32767, 32767);
  payload.qw_q15 = quantize_to_int16_t(state.q.w, 32767.0f, -32767, 32767);

  // Accel bias in milli-m/s^2
  payload.abx_mmps2 = quantize_to_int16_t(state.ab.x, 1000.0f);
  payload.aby_mmps2 = quantize_to_int16_t(state.ab.y, 1000.0f);
  payload.abz_mmps2 = quantize_to_int16_t(state.ab.z, 1000.0f);

  // Gyro bias in urad/s
  payload.wbx_uradps = quantize_to_int16_t(state.wb.x, 1000000.0f);
  payload.wby_uradps = quantize_to_int16_t(state.wb.y, 1000000.0f);
  payload.wbz_uradps = quantize_to_int16_t(state.wb.z, 1000000.0f);

  payload.h_terrain_m = h_terrain_m;
  return payload;
}

inline NominalState unpack(const ESKFStatePayload &payload) {
  NominalState state{};

  state.p.x = payload.px_m;
  state.p.y = payload.py_m;
  state.p.z = payload.pz_m;

  state.v.x = dequantize_int16_t(payload.vx_mmps, 1000.0f);
  state.v.y = dequantize_int16_t(payload.vy_mmps, 1000.0f);
  state.v.z = dequantize_int16_t(payload.vz_mmps, 1000.0f);

  state.q.x = dequantize_int16_t(payload.qx_q15, 32767.0f);
  state.q.y = dequantize_int16_t(payload.qy_q15, 32767.0f);
  state.q.z = dequantize_int16_t(payload.qz_q15, 32767.0f);
  state.q.w = dequantize_int16_t(payload.qw_q15, 32767.0f);

  state.ab.x = dequantize_int16_t(payload.abx_mmps2, 1000.0f);
  state.ab.y = dequantize_int16_t(payload.aby_mmps2, 1000.0f);
  state.ab.z = dequantize_int16_t(payload.abz_mmps2, 1000.0f);

  state.wb.x = dequantize_int16_t(payload.wbx_uradps, 1000000.0f);
  state.wb.y = dequantize_int16_t(payload.wby_uradps, 1000000.0f);
  state.wb.z = dequantize_int16_t(payload.wbz_uradps, 1000000.0f);

  return state;
}

inline float unpack_h_terrain_m(const ESKFStatePayload &payload) {
  return payload.h_terrain_m;
}

// pack and unpack Vec3
inline LabelledVec3Payload pack(const Vec3 &value, const char *label) {
  LabelledVec3Payload payload{};
  payload.x_mm = quantize_to_int16_t(value.x, 1000.0f);
  payload.y_mm = quantize_to_int16_t(value.y, 1000.0f);
  payload.z_mm = quantize_to_int16_t(value.z, 1000.0f);

  if (label != nullptr) {
    strncpy(payload.label, label, RPI_MAX_LABEL_LEN - 1);
    payload.label[RPI_MAX_LABEL_LEN - 1] = '\0';
  }

  return payload;
}

inline Vec3 unpack(const LabelledVec3Payload &payload) {
  return {dequantize_int16_t(payload.x_mm, 1000.0f),
          dequantize_int16_t(payload.y_mm, 1000.0f),
          dequantize_int16_t(payload.z_mm, 1000.0f)};
}

inline const char *unpack_label(const LabelledVec3Payload &payload) {
  return payload.label;
}

// pack and unpack IMU
inline IMUPayload pack(const ImuData &imudata) {
  // WARNING: must be the same as the IMU driver setting!
  constexpr float lsb_per_dsp = 131.0f;
  constexpr float lsb_per_g = 8192.0f;
  IMUPayload payload;
  payload.accel = quantize_to_int16_t(imudata.accel, lsb_per_g);
  payload.gyro = quantize_to_int16_t(imudata.gyro, lsb_per_dsp * DEG_PER_RAD);
  payload.timestamp = imudata.timestamp;
  return payload;
}

inline ImuData unpack(const IMUPayload &payload) {
  ImuData data;
  // WARNING: must be the same as the IMU driver setting!
  constexpr float lsb_per_dsp = 131.0f;
  constexpr float lsb_per_g = 8192.0f;
  data.accel = dequantize_int16_t(payload.accel, lsb_per_g);
  data.gyro = dequantize_int16_t(payload.gyro, lsb_per_dsp * DEG_PER_RAD);
  data.timestamp = payload.timestamp;
  return data;
}

inline TrajectoryPayload pack(const SetPoint &sp) {
  TrajectoryPayload out;
  out.timestamp = sp.timestamp;
  out.xd = sp.xd;
  out.vd = quantize_to_int16_t(sp.vd, 1000);
  out.ad = quantize_to_int16_t(sp.ad, 1000);
  out.b1d = quantize_to_int16_t(sp.b1d, 1000);
  out.dot_b1d = quantize_to_int16_t(sp.dot_b1d, 1000);

  return out;
}

inline SetPoint unpack(const TrajectoryPayload &pl) {
  SetPoint out;
  out.timestamp = pl.timestamp;
  out.xd = pl.xd;
  out.vd = dequantize_int16_t(pl.vd, 1000);
  out.ad = dequantize_int16_t(pl.ad, 1000);
  out.b1d = dequantize_int16_t(pl.b1d, 1000);
  out.dot_b1d = dequantize_int16_t(pl.dot_b1d, 1000);

  return out;
}

inline uint8_t compute_checksum(const uint8_t *bytes, size_t len) {
  uint8_t cks = bytes[0];
  for (size_t i = 1; i < len; ++i) {
    cks ^= bytes[i];
  }
  return cks;
}

/// write a message frame into the out buffer
/// but only if capacity is large enough to contain it
/// and returns the number of bytes written
template <typename PayloadType>
inline size_t build_msg_frame(const PayloadType &payload,
                              const RPiMessageType msgtype, uint8_t *out,
                              size_t capacity) {
  constexpr size_t len_payload = sizeof(PayloadType);
  static_assert(len_payload <= RPI_MAX_PAYLOAD_LEN,
                "payload too large for the len byte");
  if (capacity < len_payload + 4) {
    return 0; // doesn't fit, do nothing
  }
  if (out == nullptr) {
    return 0; // nullptr check just in case
  }
  out[0] = RPI_MESSAGE_MAGIC;
  out[1] = static_cast<uint8_t>(msgtype);
  out[2] = static_cast<uint8_t>(len_payload);
  memcpy(&out[3], reinterpret_cast<const uint8_t *>(&payload), len_payload);
  out[3 + len_payload] = compute_checksum(out, 3 + len_payload);
  return len_payload + 4;
}

struct RPiFrameParser {
  enum class State : uint8_t {
    WAIT_MAGIC = 0,
    READ_TYPE = 1,
    READ_LEN = 2,
    READ_PAYLOAD = 3,
    READ_CHECKSUM = 4
  };

  State state = State::WAIT_MAGIC;
  RPiMessageType type = RPiMessageType::UNKNOWN;
  uint8_t len = 0;
  uint8_t payload[RPI_MAX_PAYLOAD_LEN] = {0};
  uint8_t payload_idx = 0;
  uint8_t checksum_accum = 0;
  bool msg_rdy = false;

  inline void reset() {
    state = State::WAIT_MAGIC;
    len = 0;
    payload_idx = 0;
    checksum_accum = 0;
    msg_rdy = false;
  }

  /// parse a byte, returns true if a new complete msg is available
  inline bool write(uint8_t byte_in) {
    switch (state) {
    case State::WAIT_MAGIC:
      if (byte_in == RPI_MESSAGE_MAGIC) {
        checksum_accum = byte_in;
        payload_idx = 0;
        len = 0;
        msg_rdy = false;
        state = State::READ_TYPE;
      }
      return false;

    case State::READ_TYPE:
      type = static_cast<RPiMessageType>(byte_in);
      checksum_accum ^= byte_in;
      state = State::READ_LEN;
      return false;

    case State::READ_LEN:
      len = byte_in;
      checksum_accum ^= byte_in;

      if (len > RPI_MAX_PAYLOAD_LEN) {
        reset();
        return false;
      }

      if (len == 0) {
        state = State::READ_CHECKSUM;
        return false;
      }

      state = State::READ_PAYLOAD;
      return false;

    case State::READ_PAYLOAD:
      payload[payload_idx++] = byte_in;
      checksum_accum ^= byte_in;

      if (payload_idx == len) {
        state = State::READ_CHECKSUM;
      }
      return false;

    case State::READ_CHECKSUM: {
      const bool checksum_ok = checksum_accum == byte_in;
      state = State::WAIT_MAGIC;
      payload_idx = 0;
      checksum_accum = 0;
      msg_rdy = checksum_ok;
      return checksum_ok;
    }
    }

    reset();
    return false;
  }

  template <typename PayloadT> bool read(PayloadT &out) {
    if (!msg_rdy || len != sizeof(PayloadT))
      return false;
    memcpy(&out, payload, sizeof(out));
    msg_rdy = false;
    return true;
  }

  inline RPiMessageType msg_type() { return type; }
};

#endif
