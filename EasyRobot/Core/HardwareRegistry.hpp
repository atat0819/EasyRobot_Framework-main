#pragma once

#include <cstddef>
#include <cstdint>
#include <atomic>
#include "Types.hpp"
#include "EasyLog.hpp"

namespace ER {

template<typename HandleType, typename ObjectType, size_t MaxInstances>
class HardwareRegistry {
protected:
    struct Mapping {
        HandleType handle = {};
        ObjectType* instance = nullptr;
    };

    inline static Mapping registry_[MaxInstances] = {};
    inline static std::atomic<size_t> count_{0};

public:
    static void register_instance(HandleType handle, ObjectType* obj) {
        ISRSafeCriticalSection critical;
        
        size_t idx = count_.load(std::memory_order_relaxed);
        if (idx < MaxInstances) {
            registry_[idx].handle = handle;
            registry_[idx].instance = obj;
            count_.store(idx + 1, std::memory_order_release);
        } else {
            LOG_E("Registry full!");
        }
    }

    static void unregister_instance(HandleType handle) {
        ISRSafeCriticalSection critical;
        
        size_t cur = count_.load(std::memory_order_relaxed);
        for (size_t i = 0; i < cur; ++i) {
            if (registry_[i].handle == handle) {
                size_t last = cur - 1;
                if (i != last) {
                    registry_[i] = registry_[last];
                }
                registry_[last].handle = {};
                registry_[last].instance = nullptr;
                count_.store(last, std::memory_order_release);
                return;
            }
        }
    }

    static ObjectType* get_instance(HandleType handle) {
        ISRSafeCriticalSection critical;
        
        size_t cur = count_.load(std::memory_order_acquire);
        for (size_t i = 0; i < cur; ++i) {
            if (registry_[i].handle == handle) {
                return registry_[i].instance;
            }
        }
        return nullptr;
    }

    static bool update_instance(HandleType handle, ObjectType* new_obj) {
        ISRSafeCriticalSection critical;
        
        size_t cur = count_.load(std::memory_order_acquire);
        for (size_t i = 0; i < cur; ++i) {
            if (registry_[i].handle == handle) {
                registry_[i].instance = new_obj;
                return true;
            }
        }
        return false;
    }

    static size_t get_count() {
        return count_.load(std::memory_order_acquire);
    }

    template<typename Func>
    static void for_each(Func&& func) {
        ISRSafeCriticalSection critical;
        size_t cur = count_.load(std::memory_order_acquire);
        for (size_t i = 0; i < cur; ++i) {
            if (registry_[i].instance) {
                func(registry_[i].instance);
            }
        }
    }
};

}
