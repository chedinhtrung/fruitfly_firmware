#pragma once
#include "main.h"
#include "masterclock.h"

/// A Stream is a buffer with multiple readers
/// but only one writer. It is not designed to be interrupt safe
/// but accessed synchronously in a main loop.
/// If you read too slow, you will simply loose data.
template <typename T, uint32_t N> class Stream {
  static_assert((N & (N - 1)) == 0, "N must be a power of two");
  T buf[N];
  uint32_t head = 0; // total pushes; next write goes to head % N
public:
  void push(const T &x) {
    buf[head & (N - 1)] = x;
    ++head;
  }
  bool empty() const { return head == 0; }

  /// returns the sequence number of the newest / oldest sample still in the
  /// buffer
  uint32_t newest() const { return head - 1; } // valid if !empty()
  uint32_t oldest() const {
    if (head > N) {
      return head - N;
    } else {
      return 0;
    }
  }
  /// a valid sequence number must be one that we can still access
  /// not beyond the head and not too old that it was overwritten
  bool valid(uint32_t seq) const { return seq >= oldest() && seq < head; }
  const T &at(uint32_t seq) const {
    return buf[seq & (N - 1)];
  } // caller checks valid()
};

/// copies data from a device with a read() method 
/// to a stream buffer
template <typename DeviceT, typename DataT, uint32_t N>
void copy_to_stream(DeviceT &device, Stream<DataT, N> &stream) {
  // time budgeting
  constexpr uint32_t COPY_TIME_BUDGET = 1e2; // 100us
  DataT data;
  uint32_t start = micros();
  while (micros() - start < COPY_TIME_BUDGET && device.read(data)) {
    stream.push(data);
  }
}

/// takes a stream and return the sequence number of
/// the latest sample before a timestamp. out should be set to the starting
/// point
template <typename DataT, uint32_t N>
bool get_latest_before(const Stream<DataT, N> &s, const uint32_t timestamp,
                       uint32_t &out) {
  if (out < s.oldest()) {
    out = s.oldest();
  }
  if (!s.valid(out)) {
    return false;
  }
  if (s.at(out).timestamp > timestamp) {
    return false;
  }
  while (s.valid(out + 1) && s.at(out + 1).timestamp <= timestamp) {
    out += 1;
  }
  return true;
}