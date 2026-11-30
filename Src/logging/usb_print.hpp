#include "usbd_cdc_if.h"
#include <cstdio>
#include <cstdarg>

static void usb_printf(const char *fmt, ...) {
  static char buf[128];
  va_list args;
  va_start(args, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  if (n <= 0) return;
  if (n > (int)sizeof(buf)) n = sizeof(buf);
  // Retry while the previous transfer is still in flight; give up after 10 ms
  uint32_t t0 = HAL_GetTick();
  while (CDC_Transmit_FS((uint8_t *)buf, n) == USBD_BUSY &&
         HAL_GetTick() - t0 < 10) {}
}