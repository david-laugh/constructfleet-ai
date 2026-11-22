#include "dg_diag.h"

#include <esp_heap_caps.h>

Stats g_stats;
SnapshotSlot g_snap;

HeapSnap heap_snap() {
  const uint32_t ci = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
  const uint32_t cd = MALLOC_CAP_8BIT;
  HeapSnap h;
  h.int_free = heap_caps_get_free_size(ci);
  h.int_largest = heap_caps_get_largest_free_block(ci);
  h.int_min = heap_caps_get_minimum_free_size(ci);
  h.d8_free = heap_caps_get_free_size(cd);
  h.d8_largest = heap_caps_get_largest_free_block(cd);
  h.d8_min = heap_caps_get_minimum_free_size(cd);
  return h;
}

void heap_print(const char *tag) {
  HeapSnap h = heap_snap();
  Serial.printf("DGA HEAP %s t=%lu int=%lu/%lu/%lu d8=%lu/%lu/%lu\n", tag, (unsigned long)millis(),
                (unsigned long)h.int_free, (unsigned long)h.int_largest, (unsigned long)h.int_min,
                (unsigned long)h.d8_free, (unsigned long)h.d8_largest, (unsigned long)h.d8_min);
}

void atomic_max(std::atomic<uint32_t> &a, uint32_t v) {
  uint32_t cur = a.load(std::memory_order_relaxed);
  while (v > cur && !a.compare_exchange_weak(cur, v, std::memory_order_relaxed)) {
  }
}

void SnapshotSlot::write(const Snapshot &s) {
  uint32_t q = seq_.load(std::memory_order_relaxed);
  seq_.store(q + 1, std::memory_order_relaxed);  // odd: write in progress
  std::atomic_thread_fence(std::memory_order_release);
  s_ = s;
  std::atomic_thread_fence(std::memory_order_release);
  seq_.store(q + 2, std::memory_order_release);  // even: stable
}

bool SnapshotSlot::read(Snapshot &out) const {
  for (int i = 0; i < 4; i++) {
    uint32_t a = seq_.load(std::memory_order_acquire);
    if (a & 1u) continue;
    out = s_;
    std::atomic_thread_fence(std::memory_order_acquire);
    if (seq_.load(std::memory_order_relaxed) == a) return a != 0;
  }
  return false;
}
