// Byte ring that is filled all-or-nothing and drained without ever blocking: the pump writes only as much as the
// destination reports free. Nothing here can stall the decoder, a slow or absent reader just causes counted drops.
#pragma once
#include <Arduino.h>
#include <string.h>

class TxRing {
   public:
    TxRing(uint8_t* buf, uint32_t size) : buf_(buf), size_(size) {}
    uint32_t Used() const { return (head_ - tail_ + size_) % size_; }
    uint32_t Free() const { return size_ - 1 - Used(); }
    bool Enqueue(const uint8_t* d, uint32_t n) {
        if (n > Free()) return false;
        uint32_t first = size_ - head_;
        if (first > n) first = n;
        memcpy(buf_ + head_, d, first);
        memcpy(buf_, d + first, n - first);
        head_ = (head_ + n) % size_;
        uint32_t used = Used();
        if (used > high_water) high_water = used;
        return true;
    }
    void Clear() { head_ = tail_ = 0; }
    // Writes what the destination can take right now. Returns bytes written.
    uint32_t Pump(Print& out) {
        uint32_t used = Used();
        if (!used) return 0;
        int avail = out.availableForWrite();
        if (avail <= 0) return 0;
        uint32_t n = used < (uint32_t)avail ? used : (uint32_t)avail;
        uint32_t chunk = size_ - tail_;
        if (chunk > n) chunk = n;
        size_t w = out.write(buf_ + tail_, chunk);
        tail_ = (tail_ + w) % size_;
        return w;
    }
    uint32_t high_water = 0;

   private:
    uint8_t* buf_;
    uint32_t size_;
    volatile uint32_t head_ = 0, tail_ = 0;
};
