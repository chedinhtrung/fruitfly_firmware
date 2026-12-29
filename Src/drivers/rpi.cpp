#include "rpi.hpp"
#include "main.h"

#include "masterclock.h"
#include "message_helpers.hpp"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_def.h"
#include "stm32f4xx_hal_uart.h"
#include <cstddef>
#include <stdint.h>

RPi::RPi(RPiHw hw) : hw_(hw) {}

bool RPi::setup() {
  // start rx in circular DMA
  bool ok =
      HAL_UARTEx_ReceiveToIdle_DMA(hw_.huart, in_buf, sizeof(in_buf)) == HAL_OK;
  return ok;
}

void RPi::transmit() {
  if (busy || out_buf.getWritingBufHead() == 0) {
    return; // the buf still there, just retried later if busy
  }
  // Claim the buffer BEFORE starting the DMA: TxCplt may fire before
  // HAL_UART_Transmit_DMA returns, and its busy = false must be the last write.
  busy = true;
  out_buf.swap(); // swap write and reads on the ping pong
  uint8_t *tx_buf = nullptr;
  size_t datasize = out_buf.getReadingBuf(tx_buf);
  bool ok = HAL_UART_Transmit_DMA(hw_.huart, tx_buf, datasize) == HAL_OK;
  if (!ok) { // if cant DMA transmit, do nothing and retry later. Should be
             // rare...
    busy = false;
    return;
  }
}

void RPi::handle_transmit_cplt() { busy = false; }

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

void RPi::parse_bytes(uint8_t *buf, size_t len) {
  for (int i = 0; i < len; i++) {
    if (parser.write(*(buf + i))) {
      switch (parser.msg_type()) {
      case RPiMessageType::TRAJECTORY: {
        TrajectoryPayload pl;
        if (parser.read(pl))
          setpoint_buf.write(unpack(pl));
        break;
      }
      case RPiMessageType::VIO: {
        // TODO: push to the VIO buf
        break;
      }
      case RPiMessageType::TIMESYNC: {
        TimeSyncPacket pl;
        if (parser.read(pl)) {
          pl.client_t_recv = micros(); // stamp the reception of the time sync
          sync_buf.write(pl);
        }
        break;
      }
      }
    }
  }
}

void RPi::handle_uart_rx(uint16_t pos) {
  pos %= sizeof in_buf; 
  if (pos == in_buf_pos)
    return;
  if (pos > in_buf_pos) {
    parse_bytes(&in_buf[in_buf_pos],
                pos - in_buf_pos); // simple case: one chunk
  } else {                         // wrapped: end of buffer, then start
    parse_bytes(&in_buf[in_buf_pos], sizeof in_buf - in_buf_pos);
    parse_bytes(&in_buf[0], pos);
  }
  in_buf_pos = (pos == sizeof in_buf) ? 0 : pos;
}

void RPi::handle_rx_error() {
  if (hw_.huart->RxState != HAL_UART_STATE_READY)
    return;       // RX still running
  in_buf_pos = 0; // DMA restarts at the beginning
  parser.reset();
  setup();
}

/// write a response to the time sync request
/// to the write buf, stamped client_t_send at right now 
/// which means we only allow response if we can send immediately
bool RPi::handle_timesync_req() {
  // only answer when the reply can leave right away, or client_t_send is wrong
  if (busy || out_buf.getWritingBufHead() != 0) return false;
  TimeSyncPacket pkt;
  if (!sync_buf.read(pkt)) return false;
  pkt.client_t_send = micros();
  write(pkt, RPiMessageType::TIMESYNC);
  return true;
}