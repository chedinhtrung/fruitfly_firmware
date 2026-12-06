#ifndef DEVICE_RPI_H
#define DEVICE_RPI_H
#include <array>
#include <cstdint>

#define RPI_SERIAL piSerial
#include "config.hpp"
#include "main.h"
#include "message_helpers.hpp"
#include "stream.hpp"

struct RPiHw {
  UART_HandleTypeDef *huart;
};

static constexpr uint8_t NUM_TYPES = 7;

struct TxSchedule {
  uint32_t period_ms;
  uint32_t last_tx_ms = 0;
  uint32_t seq;
};

class RPi {
public:
  explicit RPi(RPiHw hw);

  bool msg_due(RPiMessageType type) const;

  void handle_tx_int();

  template <typename DataT, uint32_t N>
  void write(const Stream<DataT, N> &stream, RPiMessageType msgtype) {
    bool can_publish = msg_due(msgtype) && !busy;
    if (!can_publish)
      return;
    const auto idx = static_cast<size_t>(msgtype);
    auto &schedule = msg_schedule[idx];
    if (schedule.seq < stream.oldest()) {
      schedule.seq = stream.oldest();
    }
    if (stream.valid(schedule.seq)) {
      constexpr size_t bufsize = sizeof(tx_buf);
      size_t capacity = bufsize - buf_idx;
      auto payload = pack(stream.at(schedule.seq));
      size_t written =
          build_msg_frame(payload, msgtype, tx_buf + buf_idx, capacity);
      buf_idx += written;
      if (written) {
        schedule.seq += 1;
        schedule.last_tx_ms = HAL_GetTick();
      }
    }
  };

  /// CAUTION! This does NOT pack data, pack first then pass to it!
  template <typename PayloadType>
  void write(const PayloadType &data, RPiMessageType msgtype) {
    bool can_publish = msg_due(msgtype) && !busy;
    if (!can_publish)
      return;
    constexpr size_t bufsize = sizeof(tx_buf);
    size_t capacity = bufsize - buf_idx;
    size_t written = build_msg_frame(data, msgtype, tx_buf + buf_idx, capacity);
    if (written) {
      const auto idx = static_cast<size_t>(msgtype);
      auto &schedule = msg_schedule[idx];
      schedule.last_tx_ms = HAL_GetTick();
      buf_idx += written;
    }
  };

  void transmit();
  void handle_transmit_cplt();
  /// call from HAL_UART_ErrorCallback. Safe on any uart error: only acts if
  /// the TX transfer was actually stopped (rx errors leave it untouched)
  void handle_tx_error();

private:
  volatile bool busy = false;

  std::array<TxSchedule, NUM_TYPES> msg_schedule{{
      {0},    // 0x00 - unused
      {40},   // 0x01 - state: 25 Hz
      {100},  // 0x02 = labeled scalar 10Hz
      {100},  // 0x03 = labeled Vec3 10Hz
      {1000}, // 0x04 = string
      {0},    // 0x05 = control as fast as needed
      {0},    // 0x06 = RAW_IMU as fast as it is produced
  }};

  uint8_t tx_buf[256];
  size_t buf_idx = 0;

  RPiHw hw_;
};

#endif
