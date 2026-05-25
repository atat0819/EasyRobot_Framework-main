#pragma once

#include <cstdint>
#include "FrameworkConfig.hpp"

extern "C" {
#ifdef HAL_IWDG_MODULE_ENABLED
#include "iwdg.h"
#endif
#include "stm32f4xx_hal.h"
}

namespace ER {

class Watchdog {
public:
    static Watchdog& instance() {
        static Watchdog inst;
        return inst;
    }
    
    void feed() {
#ifdef HAL_IWDG_MODULE_ENABLED
        HAL_IWDG_Refresh(&hiwdg);
        feed_count_ = 0;
#endif
    }
    
    uint32_t get_feed_count() const {
        return feed_count_;
    }
    
    void set_feed_threshold(uint32_t threshold) {
        feed_threshold_ = threshold;
    }
    
    bool should_feed() const {
        return feed_count_ >= feed_threshold_;
    }
    
    void tick() {
        feed_count_++;
    }
    
    static constexpr uint32_t TIMEOUT_MS = ER_WATCHDOG_TIMEOUT_MS;

#ifdef DEBUG
    void test_trigger_reset(uint32_t delay_ms) {
        HAL_Delay(delay_ms);
    }
#endif

private:
    Watchdog() : feed_count_(0), feed_threshold_(100) {}
    
    uint32_t feed_count_;
    uint32_t feed_threshold_;
};

inline void feed_watchdog() {
    Watchdog::instance().feed();
}

#ifdef DEBUG
inline void test_watchdog_reset() {
    HAL_Delay(2000);
}
#endif

}
