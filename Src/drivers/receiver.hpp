#ifndef RECEIVER_H
#define RECEIVER_H

#include "abstract_drivers.hpp"
#include "main.h"
#include "ring_buf.hpp"
#include "shared_types.hpp"
#include "stm32f4xx_hal_uart.h"
#include <cstdint>
#include "masterclock.h"

#define PPM_PIN 6

#define RECEIVER_UPDATE_HZ 1000 //Hz
constexpr float RECEIVER_SAMPLE_T = 1.0f/RECEIVER_UPDATE_HZ * 1e6;

struct ReceiverHw {
  UART_HandleTypeDef *huart;
};

class PPMReceiver : public ReceiverDriver {
public:
  PPMReceiver(ReceiverHw hw);

  bool read(PPMCommand &cmd) override;
  bool read(RPICommand &cmd) override;

  bool read(){
    uint32_t now = micros();
    if (time_abs_diff_us(last_read, now) > RECEIVER_SAMPLE_T){
      last_read = now;
      data_valid = read(latest);
      return data_valid;
    }
    return false;
  }

  bool setup();
  void handle_uart_dma_int(uint16_t pos);

  bool ok = false;
  bool data_valid = false;
  uint32_t last_timestamp;
  PPMCommand latest;
  uint32_t ring_drops() const { return buf.drop; } // DEBUG

private:
  ReceiverHw hw_;
  /// byte buffer for DMA
  uint8_t rx_circ_[128]; // DMA writes, we read
  uint16_t last_ = 0;    // how far we've parsed

  RingBuffer<IBusFrame, 16> buf;
  uint8_t parse_step = 0;  

  IBusFrame* slot = nullptr;
  bool parse_char(uint8_t b);
  void parse_bytes(const uint8_t *data, size_t len);

  bool checksum();
  uint32_t last_read;
};

class RPIReceiver : public ReceiverDriver {
public:
  bool read(PPMCommand &cmd) override;
  bool read(RPICommand &cmd) override;
};

#endif
