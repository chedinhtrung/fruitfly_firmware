#ifndef DEVICE_RPI_H
#define DEVICE_RPI_H
#include "masterclock.h"
#include "shared_types.hpp"
#include <array>
#include <cstddef>
#include <cstdint>

#define RPI_SERIAL piSerial
#include "config.hpp"
#include "main.h"
#include "message_helpers.hpp"
#include "ring_buf.hpp"
#include "stream.hpp"

struct RPiHw {
  UART_HandleTypeDef *huart;
};

static constexpr uint8_t NUM_TYPES = 10;

struct TxSchedule {
  uint32_t period_ms;
  uint32_t last_tx_ms = 0;
  uint32_t seq; // some schedules uses streams, which needs sequence numbers
};

class RPi {
public:
  explicit RPi(RPiHw hw);
  bool setup();

  bool msg_due(RPiMessageType type) const;

  void handle_tx_int();

  template <typename DataT, uint32_t N>

  // pop some data from a stream, construct a message and write it onto UART
  // this is for raw IMU for VIO
  void write(const Stream<DataT, N> &stream, RPiMessageType msgtype) {
    bool can_publish = msg_due(msgtype);

    if (!can_publish)
      return;

    const size_t idx = static_cast<size_t>(msgtype);
    auto &schedule = msg_schedule[idx];
    if (schedule.seq < stream.oldest()) {
      schedule.seq = stream.oldest();
    }

    // dump as much from the stream as possible
    while (stream.valid(schedule.seq)) {
      uint8_t *slot = nullptr;
      size_t capacity = out_buf.getWriteSlot(slot);
      auto payload = pack(stream.at(schedule.seq));

      size_t written = build_msg_frame(payload, msgtype, slot, capacity);
      size_t &buf_head = out_buf.getWritingBufHead();
      buf_head += written;

      if (written) {
        schedule.seq += 1;
        schedule.last_tx_ms = HAL_GetTick();
      } else {
        break;
      }
    }
  };

  /// CAUTION! This does NOT pack data, pack first then pass to it!
  /// Otherwise it will just wrap the PayloadType data and dump it on the wire
  template <typename PayloadType>
  void write(const PayloadType &data, RPiMessageType msgtype) {
    bool can_publish = msg_due(msgtype);
    if (!can_publish)
      return;

    uint8_t *slot = nullptr;
    size_t capacity = out_buf.getWriteSlot(slot);
    size_t written = build_msg_frame(data, msgtype, slot, capacity);
    size_t &buf_head = out_buf.getWritingBufHead();
    buf_head += written;

    if (written) {
      const auto idx = static_cast<size_t>(msgtype);
      auto &schedule = msg_schedule[idx];
      schedule.last_tx_ms = HAL_GetTick();
    }
  };

  void transmit();
  void handle_transmit_cplt();
  /// call from HAL_UART_ErrorCallback. Safe on any uart error: only acts if
  /// the TX transfer was actually stopped (rx errors leave it untouched)
  void handle_tx_error();
  bool handle_timesync_req();
  void handle_uart_rx(uint16_t pos);
  void handle_rx_error();

private:
  void parse_bytes(uint8_t *buf, size_t len);
  volatile bool busy = false;

  std::array<TxSchedule, NUM_TYPES> msg_schedule{{
      {0},    // 0x00 - unused
      {40},   // 0x01 - state: 25 Hz
      {100},  // 0x02 = labeled scalar 10Hz
      {100},  // 0x03 = labeled Vec3 10Hz
      {1000}, // 0x04 = string
      {0},    // 0x05 = control as fast as needed
      {0},    // 0x06 = IMU as fast as it is produced
      {0},    // 0x07 = time sync
      {0},    // 0x08 = trajectory 
      {0},    // 0x09 = vio
  }};

  PingPongBuf<256> out_buf;
  uint8_t in_buf[256];
  uint16_t in_buf_pos;

  // message boards that controllers / eskf / etc can read()
  RingBuffer<SetPoint, 32> setpoint_buf;
  RingBuffer<VioData, 64> vio_buf;
  RingBuffer<TimeSyncPacket, 16> sync_buf;

  RPiFrameParser parser;

  RPiHw hw_;
};

#endif