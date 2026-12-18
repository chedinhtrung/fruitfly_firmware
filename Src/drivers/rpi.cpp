#include "rpi.hpp"
#include "main.h"

#include "message_helpers.hpp"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_def.h"
#include "stm32f4xx_hal_uart.h"

RPi::RPi(RPiHw hw) : hw_(hw) {}

void RPi::transmit() {
  if (busy) {return;}
  // Claim the buffer BEFORE starting the DMA: TxCplt may fire before
  // HAL_UART_Transmit_DMA returns, and its busy = false must be the last write.
  busy = true;
  bool ok = HAL_UART_Transmit_DMA(hw_.huart, tx_buf, buf_idx) == HAL_OK;
  if (!ok){ // if cant DMA transmit, just drop. It should be rare
    buf_idx = 0;
    busy = false;
    return;
  }
}

void RPi::handle_transmit_cplt() { busy = false; buf_idx = 0;}

void RPi::handle_tx_error() {
  // HAL aborted the transfer (gState back to READY) and TxCplt will never
  // come: release the buffer, drop its content. If TX is still running,
  // the error was on the RX side and this is a no-op.
  if (busy && hw_.huart->gState != HAL_UART_STATE_BUSY_TX) {
    busy = false;
    buf_idx = 0;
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