#pragma once

#include "Types.hpp"
#include <cstdint>
#include <atomic>

extern "C" {
#include "stm32f4xx_hal.h"
}

namespace ER {
namespace Common {

enum class DeviceStatus {
    OFFLINE = 1,
    ONLINE = 0
};

class StateWatch {
public:
    StateWatch() : timeout_ms_(100), update_time_(0), last_update_time_(0), status_(DeviceStatus::OFFLINE) {}

    explicit StateWatch(uint32_t timeout_ms)
        : timeout_ms_(timeout_ms), update_time_(0), last_update_time_(0), status_(DeviceStatus::OFFLINE) {}

    void updateTime() {
        update_time_.store(HAL_GetTick(), std::memory_order_release);
    }

    void updateLastTime() {
        last_update_time_.store(HAL_GetTick(), std::memory_order_release);
    }

    void checkStatus() {
        uint32_t cur = update_time_.load(std::memory_order_acquire);
        uint32_t last = last_update_time_.load(std::memory_order_acquire);

        uint32_t time_diff;
        if (cur < last) {
            time_diff = cur + (0xFFFFFFFF - last);
        } else {
            time_diff = cur - last;
        }

        if (time_diff >= timeout_ms_) {
            status_.store(DeviceStatus::OFFLINE, std::memory_order_release);
        } else {
            status_.store(DeviceStatus::ONLINE, std::memory_order_release);
        }
    }

    DeviceStatus getStatus() const {
        return status_.load(std::memory_order_acquire);
    }

    uint32_t getTimeout() const { return timeout_ms_; }

private:
    uint32_t timeout_ms_;
    std::atomic<uint32_t> update_time_;
    std::atomic<uint32_t> last_update_time_;
    std::atomic<DeviceStatus> status_;
};

}
}
