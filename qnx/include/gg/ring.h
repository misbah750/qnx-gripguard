// Bounded single-producer / single-consumer ring buffer (GG-FR-035, GG-NFR-008).
// The safety thread pushes; the low-priority logger thread pops. Never blocks,
// never allocates; overflow is counted, not hidden.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace gg {

template <typename T, size_t N>
class SpscRing {
    static_assert((N & (N - 1)) == 0, "N must be a power of two");

public:
    bool push(const T& item) {
        const size_t head = head_.load(std::memory_order_relaxed);
        const size_t tail = tail_.load(std::memory_order_acquire);
        if (head - tail >= N) {
            overflow_.fetch_add(1, std::memory_order_relaxed);
            return false;
        }
        buf_[head & (N - 1)] = item;
        head_.store(head + 1, std::memory_order_release);
        return true;
    }

    bool pop(T& item) {
        const size_t tail = tail_.load(std::memory_order_relaxed);
        const size_t head = head_.load(std::memory_order_acquire);
        if (tail == head) return false;
        item = buf_[tail & (N - 1)];
        tail_.store(tail + 1, std::memory_order_release);
        return true;
    }

    uint32_t overflow() const { return overflow_.load(std::memory_order_relaxed); }

private:
    T buf_[N];
    std::atomic<size_t> head_{0};
    std::atomic<size_t> tail_{0};
    std::atomic<uint32_t> overflow_{0};
};

}  // namespace gg
