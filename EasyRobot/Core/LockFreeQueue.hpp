#pragma once

#include <atomic>
#include <cstdint>
#include <cstddef>

namespace ER {

template<typename T, size_t Capacity>
class SPSCQueue {
    static_assert((Capacity & (Capacity - 1)) == 0, "Capacity must be power of 2");
    static_assert(Capacity >= 2, "Capacity must be at least 2");
    static_assert(Capacity <= 1024, "Capacity should not exceed 1024 for embedded systems");
    
public:
    SPSCQueue() : head_(0), tail_(0) {}
    
    bool push(const T& item) {
        const size_t current_head = head_.load(std::memory_order_relaxed);
        const size_t current_tail = tail_.load(std::memory_order_acquire);
        
        if (current_head - current_tail >= Capacity) {
            return false;
        }
        
        buffer_[current_head & (Capacity - 1)] = item;
        head_.store(current_head + 1, std::memory_order_release);
        return true;
    }
    
    bool push_from_isr(const T& item) {
        return push(item);
    }
    
    bool pop(T& item) {
        const size_t current_tail = tail_.load(std::memory_order_relaxed);
        const size_t current_head = head_.load(std::memory_order_acquire);
        
        if (current_head == current_tail) {
            return false;
        }
        
        item = buffer_[current_tail & (Capacity - 1)];
        tail_.store(current_tail + 1, std::memory_order_release);
        return true;
    }
    
    bool empty() const {
        return head_.load(std::memory_order_acquire) == 
               tail_.load(std::memory_order_acquire);
    }
    
    size_t size() const {
        return head_.load(std::memory_order_acquire) - 
               tail_.load(std::memory_order_acquire);
    }
    
    constexpr size_t capacity() const {
        return Capacity;
    }
    
    bool full() const {
        return size() >= Capacity;
    }
    
    float usage() const {
        return static_cast<float>(size()) / static_cast<float>(Capacity);
    }

private:
    T buffer_[Capacity];
    std::atomic<size_t> head_;
    std::atomic<size_t> tail_;
};

}
