#include "rpi.hpp"
#include "main.h"

#include "message_helpers.hpp"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_def.h"
#include "stm32f4xx_hal_uart.h"
#include <stdint.h>

RPi::RPi(RPiHw hw) : hw_(hw) {}

void RPi::transmit() {
  if (busy || out_buf.getWritingBufHead() == 0) {
    return; // the buf still there, just retried later if busy
  }
  // Claim the buffer BEFORE starting the DMA: TxCplt may fire before
  // HAL_UART_Transmit_DMA returns, and its busy = false must be the last write.
  busy = true;
  out_buf.swap(); // swap write and reads on the ping pong
  uint8_t* tx_buf = nullptr;
  size_t datasize = out_buf.getReadingBuf(tx_buf);
  bool ok = HAL_UART_Transmit_DMA(hw_.huart, tx_buf, datasize) == HAL_OK;
  if (!ok) { // if cant DMA transmit, do nothing and retry later. Should be rare...
    busy = false;
    return;
  }
}

void RPi::handle_transmit_cplt() {
  busy = false;
}

void RPi::handle_tx_error() {
  // HAL aborted the transfer (gState back to READY) and TxCplt will never
  // come: release the buffer, drop its content. If TX is still running,
  // the error was on the RX side and this is a no-op.
  if (busy && hw_.huart->gState != HAL_UART_STATE_BUSY_TX) {
    busy = false;
  }
}

bool RPi::msg_due(RPiMessageType type) const {
  const auto idx = static_cast<size_t>(type);
  if (idx >= msg_schedule.size())
    return false;
  const auto &schedule = msg_schedule[idx];
  const uint32_t now = HAL_GetTick();
  return (uint32_t)(now - schedule.last_tx_ms) >= schedule.period_ms;
}

// WIP
bool RPi::handle_timesync_req() {

  static uint32_t last_sync = 0;
  constexpr uint32_t SYNC_PERIOD = 2e6;
  if (micros() - last_sync < SYNC_PERIOD) {
    return true;
  }
}