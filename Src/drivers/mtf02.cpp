#include "mtf02.hpp"
#include "abstract_drivers.hpp"
#include "masterclock.h"
#include "shared_types.hpp"
#include "stm32f4xx_hal_def.h"
#include <cstddef>
#include <stdint.h>

MTF02::MTF02(OpticalFlowHw hw) { hw_ = hw; }

bool MTF02::setup() {
  last_ = 0;
  reset_parser();
  return HAL_UARTEx_ReceiveToIdle_DMA(hw_.huart, rx_circ_, sizeof(rx_circ_)) ==
         HAL_OK;
}

bool MTF02::read(MTF02Data &out) { return buf.read(out); }

void MTF02::parse_bytes(const uint8_t *data, size_t len) {
  for (size_t i = 0; i < len; ++i) {
    if (slot == nullptr) slot = buf.getSlot();            // try to (re)acquire before each byte
    if (parse_char(data[i])) {
      if (slot->data.msg_id_ == kRangeMsgId && slot->data.len_ == sizeof(MTF02Payload)) {
        buf.commitSlot();
        slot = buf.getSlot();
      }
      // else: valid frame but not the message we want, no need to do anything
    }
  }
}

bool MTF02::parse_char(const uint8_t byte_in) {
  if (slot == nullptr) {
    return false;
  } // require that we already have a slot
  switch (parse_step) {
  case 0:
    if (byte_in == kHead) {
      slot->data.stx_ = byte_in;
      slot->timestamp = micros();
      parse_step = 1;
    }
    break;
  case 1:
    slot->data.dev_id_ = byte_in;
    parse_step = 2;
    break;
  case 2:
    slot->data.sys_id_ = byte_in;
    parse_step = 3;
    break;
  case 3:
    slot->data.msg_id_ = byte_in;
    parse_step = 4;
    break;
  case 4:
    slot->data.seq_ = byte_in;
    parse_step = 5;
    break;
  case 5:
    slot->data.len_ = byte_in;
    if (slot->data.len_ == 0) {
      parse_step = 7;
    } else if (slot->data.len_ > kMaxPayloadLen) {
      buf.cancelSlot();
      slot = nullptr;
      reset_parser();
    } else {
      parse_step = 6;
    }
    break;
  case 6:
    *((uint8_t *)(&slot->data.payload) + payload_cnt_) = byte_in;
    payload_cnt_ += 1;
    if (payload_cnt_ == slot->data.len_) {
      parse_step = 7;
    }
    break;
  case 7:
    slot->data.checksum_ = byte_in;
    if (checksum_ok()) {
      reset_parser();
      return true;
    }
    buf.cancelSlot();
    slot = nullptr;
    reset_parser();
    return false;
  default:
    buf.cancelSlot();
    slot = nullptr;
    reset_parser();
    break;
  }
  return false;
}

bool MTF02::checksum_ok() const {
  const MTF02Frame &frame = slot->data;
  const uint8_t *p = (const uint8_t *)(&frame);
  uint8_t sum = 0;
  for (size_t i = 0; i < 6 + frame.len_; ++i) {
    sum += p[i];
  }
  return sum == frame.checksum_;
}

void MTF02::reset_parser() {
  parse_step = 0;
  payload_cnt_ = 0;
}

/// callback for UART1 DMA 
void MTF02::handle_uart_dma_int(uint16_t pos) {
  if (pos == last_)
    return;
  if (pos > last_) {
    parse_bytes(&rx_circ_[last_], pos - last_); // simple case: one chunk
  } else { // wrapped: end of buffer, then start
    parse_bytes(&rx_circ_[last_], sizeof rx_circ_ - last_);
    parse_bytes(&rx_circ_[0], pos);
  }
  last_ = (pos == sizeof rx_circ_) ? 0 : pos;
}
