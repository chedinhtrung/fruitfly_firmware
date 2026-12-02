#ifndef MTF02_H
#define MTF02_H

#include "abstract_drivers.hpp"
#include "fc_math.hpp"
#include "main.h"
#include "ring_buf.hpp"
#include "shared_types.hpp"
#include <stdint.h>
#include "masterclock.h"

class MTF02 : public OpticalFlowDriver {
public:
  explicit MTF02(OpticalFlowHw hw);

  bool setup() override;
  bool read(MTF02Data &out) override;
  void handle_uart_dma_int(uint16_t pos);

private:
  OpticalFlowHw hw_;
  /// byte buffer for DMA
  uint8_t rx_circ_[128]; // DMA writes, we read
  uint16_t last_ = 0;    // how far we've parsed
  static constexpr uint8_t kHead = 0xEF;
  static constexpr uint8_t kRangeMsgId = 0x51;
  static constexpr uint8_t kMaxPayloadLen = 20;

  RingBuffer<MTF02Data, 8> buf;

  MTF02Data *slot = nullptr;

  uint8_t parse_step = 0;
  uint16_t payload_cnt_ = 0;

  bool parse_char(const uint8_t byte_in);
  void parse_bytes(const uint8_t *buffer, size_t len);
  bool checksum_ok() const;
  void reset_parser();

  uint32_t last_read;
};

#endif
