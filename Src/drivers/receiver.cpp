#include "receiver.hpp"
#include "logging.hpp"
#include "masterclock.h"
#include "shared_types.hpp"
#include <cstddef>
#include <cstdint>

PPMReceiver::PPMReceiver(ReceiverHw hw) { hw_ = hw; }

bool PPMReceiver::setup() {
  last_ = 0;
  /// setup the receiver's UART DMA in circular mode
  ok = HAL_UARTEx_ReceiveToIdle_DMA(hw_.huart, rx_circ_, sizeof(rx_circ_)) ==
       HAL_OK;
  return ok;
}

void PPMReceiver::parse_bytes(const uint8_t *data, size_t len) {
  for (size_t i = 0; i < len; ++i) {
    if (slot == nullptr)
      slot = buf.getSlot(); // try to (re)acquire before each byte
    if (parse_char(data[i])) {
      buf.commitSlot();
      slot = buf.getSlot();
    }
  }
}

bool PPMReceiver::parse_char(uint8_t b) {
  if (slot == nullptr) {
    return false;
  }
  // len
  if (parse_step == 0) {
    if (b != 0x20) {
      return false;
    } // ibus always 32 bytes
    slot->len = b;
    parse_step += 1;
    slot->timestamp = micros();
    return false;
  }
  // command
  if (parse_step == 1) {
    if (b != 0x40) {
      if (b == 0x20) {return false;}
      parse_step = 0;
      return false;
    }
    slot->command = b;
    parse_step += 1;
    return false;
  }
  // channels
  if (parse_step <= 29) {
    *((uint8_t *)(&slot->channels) + parse_step - 2) = b;
    parse_step += 1;
    return false;
  }
  // checksum
  if (parse_step == 30) {
    *((uint8_t *)(&slot->checksum)) = b;
    parse_step += 1;
    return false;
  }
  if (parse_step == 31) {
    *((uint8_t *)(&slot->checksum) + 1) = b;
    parse_step = 0;
    return (checksum());
  }
  return false;
}

bool PPMReceiver::checksum() {
  uint16_t sum = 0xFFFF;

  for (int i = 0; i < 30; i++) {
    sum -= ((uint8_t *)(slot))[i];
  }

  return sum == slot->checksum;
}

bool PPMReceiver::read(PPMCommand &cmd) {
  IBusFrame frame;
  // read channels from i Bus
  bool read_ok = buf.read(frame);
  if (!read_ok) {
    return false;
  }
  cmd.timestamp = frame.timestamp;
  cmd.C1 = static_cast<float>(frame.channels[0]);
  cmd.C2 = static_cast<float>(frame.channels[1]);
  cmd.C3 = static_cast<float>(frame.channels[2]);
  cmd.C4 = static_cast<float>(frame.channels[3]);
  cmd.C5 = static_cast<float>(frame.channels[4]);
  cmd.C6 = static_cast<float>(frame.channels[5]);
  cmd.C7 = static_cast<float>(frame.channels[6]);
  cmd.C8 = static_cast<float>(frame.channels[7]);
  cmd.C9 = static_cast<float>(frame.channels[8]);
  cmd.C10 = static_cast<float>(frame.channels[9]);

  // Prevent zeroes at startup
  if (cmd.C3 < 1000.0f) {
    cmd.C3 = 1000.0f;
  } else if (cmd.C3 > 2000.0f) {
    cmd.C3 = 2000.0f;
  }

  if (cmd.C4 < 900.0f) {
    cmd.C4 = 1500.0f;
  } else if (cmd.C4 > 2000.0f) {
    cmd.C4 = 2000.0f;
  }

  if (cmd.C2 < 900.0f) {
    cmd.C2 = 1500.0f;
  } else if (cmd.C2 > 2000.0f) {
    cmd.C2 = 2000.0f;
  }

  if (cmd.C1 < 900.0f) {
    cmd.C1 = 1500.0f;
  } else if (cmd.C1 > 2000.0f) {
    cmd.C1 = 2000.0f;
  }

  if (cmd.C5 < 900.0f) {
    cmd.C5 = 1000.0f;
  } else if (cmd.C5 > 2000.0f) {
    cmd.C5 = 2000.0f;
  }

  return true;
}

void PPMReceiver::handle_uart_dma_int(uint16_t pos) {
  pos %= sizeof(rx_circ_); 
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

bool PPMReceiver::read(RPICommand &cmd) {
  (void)cmd;
  // Placeholder: PPM driver does not produce RPI command packets.
  return false;
}

bool RPIReceiver::read(PPMCommand &cmd) {
  (void)cmd;
  // Placeholder: RPI driver does not produce PPM command packets.
  return false;
}

bool RPIReceiver::read(RPICommand &cmd) {
  (void)cmd;
  // Placeholder: RPI transport decode to be implemented.
  return false;
}
