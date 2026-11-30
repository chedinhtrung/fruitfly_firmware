#include "usb_serial.hpp"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"
#include <cstdarg>
#include <cstdio>

extern USBD_HandleTypeDef hUsbDeviceFS;
UsbSerial usb_serial;

static bool usb_ready() {
  return hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED &&
         hUsbDeviceFS.pClassData != nullptr;
}

void UsbSerial::printf(const char *fmt, ...) {
  char buf[TX_SIZE];
  va_list args;
  va_start(args, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  if (n <= 0) return;
  if (n >= (int)sizeof(buf)) n = sizeof(buf) - 1; // truncated

  // Whole message or nothing, so the output never has half-lines
  if (!usb_ready() || (uint32_t)n > fifo_.free_space()) { ++dropped; return; }
  for (int i = 0; i < n; ++i) fifo_.write(buf[i]);
  update();
}

void UsbSerial::update() {
  if (!usb_ready()) { fifo_.empty(); return; } // host gone: discard backlog
  if (((USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData)->TxState != 0) return;

  size_t n = 0;
  char c;
  while (n < TX_SIZE && fifo_.read(c)) tx_[n++] = (uint8_t)c;
  if (n) CDC_Transmit_FS(tx_, (uint16_t)n); // can't be busy: checked TxState
}
