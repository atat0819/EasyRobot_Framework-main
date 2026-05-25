#pragma once

#include "EventTypes.hpp"
#include <atomic>
#include <cstddef>

namespace ER {

template<size_t N>
class LockFreeEventQueue {
    static_assert((N != 0) && ((N & (N - 1)) == 0), 
                  "Queue size must be power of 2 for bitwise modulo!");

private:
    EventPacket buffer_[N];
    alignas(32) std::atomic<size_t> head_{0};
    alignas(32) std::atomic<size_t> tail_{0};

public:
    LockFreeEventQueue() = default;

    bool push_from_isr(const EventPacket& event) {
        size_t current_head = head_.load(std::memory_order_relaxed);
        size_t next_head = (current_head + 1) & (N - 1);

        if (next_head == tail_.load(std::memory_order_acquire)) {
            return false;
        }

        buffer_[current_head] = event;
        head_.store(next_head, std::memory_order_release);
        return true;
    }

    bool push(const EventPacket& event) {
        return push_from_isr(event);
    }

    bool pop(EventPacket& out_event) {
        size_t current_tail = tail_.load(std::memory_order_relaxed);

        if (current_tail == head_.load(std::memory_order_acquire)) {
            return false;
        }

        out_event = buffer_[current_tail];
        tail_.store((current_tail + 1) & (N - 1), std::memory_order_release);
        return true;
    }

    bool empty() const {
        return head_.load(std::memory_order_acquire) == 
               tail_.load(std::memory_order_acquire);
    }

    size_t size() const {
        size_t h = head_.load(std::memory_order_acquire);
        size_t t = tail_.load(std::memory_order_acquire);
        return h - t;
    }

    constexpr size_t capacity() const {
        return N - 1;
    }
};

using GlobalEventQueue = LockFreeEventQueue<64>;

inline GlobalEventQueue& get_event_queue() {
    static GlobalEventQueue instance;
    return instance;
}

}
