#ifndef RING_BUF
#define RING_BUF
#include "shared_types.hpp"
#include <cstdint>
#include <atomic>

template <typename T, uint32_t BUFSIZE> class RingBuffer {
private:
  T buf[BUFSIZE];
  std::atomic<uint32_t> head{0}, tail{0};
  static_assert(std::atomic<uint32_t>::is_always_lock_free);

  volatile uint32_t drop = 0;

public:
  inline bool read(T &out) {
    uint32_t t = tail.load(); 
    if (t == head.load()) {
      return false;
    }
    out = buf[t];
    tail.store((t + 1) % BUFSIZE);
    return true;
  }

  inline bool write(T instance) {
    uint32_t h = head.load();
    if ((h+1)%BUFSIZE == tail.load()) {
      drop = drop+1;
      return false;
    }
    buf[h] = instance;
    head.store((h + 1) % BUFSIZE);
    return true;
  }
};

#endif