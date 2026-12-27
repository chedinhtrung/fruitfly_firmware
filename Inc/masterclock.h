#pragma once
#include "main.h"
#include <cstdint>

// Use TIM2 for global time keeping
// configured PSC and ARR with CubeMX
// overflow time ~71 min at microsec resolution
// Does not matter since we need time diff nowhere near that
// absolute time (e.g epoch time) is a task of the flight computer
#define SYSTIM TIM2

struct TimeSyncPacket{
  uint32_t host_t_send; 
  uint32_t client_t_recv; 
  uint32_t client_t_send;
};

inline uint32_t micros() { return SYSTIM->CNT; }

inline uint32_t time_abs_diff_us(uint32_t a, uint32_t b) {
  // compute absolute time diff in micros. Doesnt matter if it overflows
  int32_t d = (int32_t)(a - b);
  return d >= 0 ? (uint32_t)d : (uint32_t)(-d);
}