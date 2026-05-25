#pragma once

#include "Types.hpp"
#include "Telemetry.hpp"
#include "FrameworkConfig.hpp"
#include <atomic>
#include <cstring>
#include <type_traits>

namespace ER {

template<typename T>
class FastTopic {
    static_assert(std::is_trivially_copyable<T>::value, 
                  "FastTopic requires trivially copyable types for zero-copy");

public:
    static_assert(sizeof(T) <= ER_TOPIC_MAX_SIZE, "FastTopic type size should not exceed ER_TOPIC_MAX_SIZE bytes for embedded systems");

private:
    alignas(8) T buffers_[2];
    std::atomic<uint8_t> write_index_{0};
    std::atomic<T*> current_read_ptr_;
    const char* name_{nullptr};
    std::atomic<bool> telemetry_registered_{false};

public:
    FastTopic() 
        : buffers_{}
        , write_index_(0)
        , current_read_ptr_(&buffers_[0])
        , name_{nullptr}
        , telemetry_registered_{false}
    {}
    
    explicit FastTopic(const char* name, bool register_telemetry = false) 
        : buffers_{}
        , write_index_(0)
        , current_read_ptr_(&buffers_[0])
        , name_{name}
        , telemetry_registered_{false}
    {
        if (register_telemetry && name) {
            register_to_telemetry();
        }
    }

    void publish(const T& data) {
        uint8_t current_idx = write_index_.load(std::memory_order_acquire);
        uint8_t bg_idx = 1 - current_idx;
        
        std::atomic_thread_fence(std::memory_order_release);
        std::memcpy(&buffers_[bg_idx], &data, sizeof(T));
        std::atomic_thread_fence(std::memory_order_release);
        
        current_read_ptr_.store(&buffers_[bg_idx], std::memory_order_release);
        
        write_index_.store(bg_idx, std::memory_order_release);
    }
    
    void publish_from_isr(const T& data) {
        uint8_t current_idx = write_index_.load(std::memory_order_acquire);
        uint8_t bg_idx = 1 - current_idx;
        
        std::atomic_thread_fence(std::memory_order_release);
        std::memcpy(&buffers_[bg_idx], &data, sizeof(T));
        std::atomic_thread_fence(std::memory_order_release);
        
        current_read_ptr_.store(&buffers_[bg_idx], std::memory_order_release);
        
        write_index_.store(bg_idx, std::memory_order_release);
    }

    const T* subscribe() const {
        return current_read_ptr_.load(std::memory_order_acquire);
    }

    T read() const {
        const T* ptr = subscribe();
        T result;
        std::memcpy(&result, ptr, sizeof(T));
        return result;
    }
    
    void set_name(const char* name) {
        name_ = name;
    }
    
    const char* get_name() const {
        return name_;
    }
    
    void register_to_telemetry() {
        bool expected = false;
        if (telemetry_registered_.compare_exchange_strong(expected, true, 
                std::memory_order_acq_rel)) {
            if (name_) {
                ER::register_telemetry(name_, current_read_ptr_.load(), sizeof(T));
            }
        }
    }
    
    const void* get_data_ptr() const {
        return current_read_ptr_.load();
    }
    
    size_t get_data_size() const {
        return sizeof(T);
    }
};

template<typename T>
class TopicRegistry {
public:
    static TopicRegistry& instance() {
        static TopicRegistry registry;
        return registry;
    }

    FastTopic<T>& get_topic(TopicId id) {
        uint32_t idx = static_cast<uint32_t>(id);
        if (idx >= MAX_TOPICS) {
            return dummy_;
        }
        
        if (!type_check_[idx]) {
            type_check_[idx] = true;
        }
        
        return topics_[idx];
    }

    TopicId allocate_topic(const char* name = nullptr, bool register_telemetry = false) {
        uint32_t id = next_id_.fetch_add(1, std::memory_order_relaxed);
        if (id >= MAX_TOPICS) {
            return static_cast<TopicId>(0);
        }
        
        type_check_[id] = true;
        
        if (name) {
            topics_[id].set_name(name);
            if (register_telemetry) {
                topics_[id].register_to_telemetry();
            }
        }
        
        return static_cast<TopicId>(id);
    }

private:
    TopicRegistry() : type_check_{} {}
    
    static constexpr size_t MAX_TOPICS = ER_TOPIC_MAX_TOPICS;
    FastTopic<T> topics_[MAX_TOPICS];
    FastTopic<T> dummy_;
    bool type_check_[MAX_TOPICS];
    std::atomic<uint32_t> next_id_{1};
};

template<typename T>
TopicId allocate_topic(const char* name = nullptr, bool register_telemetry = false) {
    return TopicRegistry<T>::instance().allocate_topic(name, register_telemetry);
}

template<typename T>
FastTopic<T>& get_topic(TopicId id) {
    return TopicRegistry<T>::instance().get_topic(id);
}

#define DEFINE_OBSERVABLE_TOPIC(name, type) \
    ER::FastTopic<type> name{#name, true}

}
