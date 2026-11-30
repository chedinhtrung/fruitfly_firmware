#ifndef USB_SERIAL_HPP
#define USB_SERIAL_HPP

#include "ring_buf.hpp"
#include <cstddef>
#include <cstdint>

/// Non-blocking printf over USB CDC. Output is queued in a FIFO and sent by
/// update(); if the FIFO is full or no host has the port open, the message is
/// dropped. Main-loop only: not safe from ISRs.
class UsbSerial {
public:
  __attribute__((format(printf, 2, 3))) // arg 1 is `this`
  void printf(const char *fmt, ...);

  /// Send queued bytes if USB is idle. Call regularly from the main loop.
  void update();

  uint32_t dropped = 0;

private:
  static constexpr size_t TX_SIZE = 256;
  RingBuffer<char, 1024> fifo_;
  uint8_t tx_[TX_SIZE]; // owned by the USB stack while a transfer runs
};

extern UsbSerial usb_serial;

#endif
