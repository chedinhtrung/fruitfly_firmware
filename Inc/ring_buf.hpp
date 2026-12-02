#ifndef RING_BUF
#define RING_BUF
#include "shared_types.hpp"
#include <atomic>
#include <cstdint>

template <typename T, uint32_t BUFSIZE> class RingBuffer {
private:
  T buf[BUFSIZE];

  /// head and tail of ring buf must be guarded with atomic
  /// to prevent compiler reordering
  std::atomic<uint32_t> head{0}, tail{0};
  static_assert(std::atomic<uint32_t>::is_always_lock_free);

public:
  /// slot has gone to DMA, it is writing, but head did not advance yet
  volatile bool pending = false;

  volatile uint32_t drop = 0;
  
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
    if ((h + 1) % BUFSIZE == tail.load()) {
      drop = drop + 1;
      return false;
    }
    buf[h] = instance;
    head.store((h + 1) % BUFSIZE);
    return true;
  }

  /// DMA calls this to get a buffer to write into
  inline T* getSlot() {
    uint32_t h = head.load();
    if ((h + 1) % BUFSIZE == tail.load()) {
      drop = drop + 1;
      return nullptr;
    }
    pending = true;
    return buf + h;
  }
  /// DMA advances head with this. DO NOT call manually
  /// or you risk undefined behavior
  inline bool commitSlot() {
    if (!pending) {
      return false;
    }
    pending = false;
    uint32_t h = head.load();
    head.store((h + 1) % BUFSIZE);
    return true;
  }

  /// handed to DMA, but error happens and error IRQ calls this
  inline void cancelSlot(){
    pending = false;
  }

  /// number of availabe slots left in the buffer
  inline uint32_t free_space() const {
    return (tail.load() + BUFSIZE - head.load() - 1) % BUFSIZE;
  }

  /// emptying the buffer
  inline void empty(){
    uint32_t h = head.load();
    tail.store(h);
  }
};

#endif