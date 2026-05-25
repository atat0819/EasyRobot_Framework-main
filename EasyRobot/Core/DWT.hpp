#pragma once

#include <cstdint>
#include <atomic>

extern "C" {
#include "stm32f4xx.h"
}

namespace ER {

class DWTCounter {
public:
    static void init() {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CYCCNT = 0;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }

    static uint32_t get_cycle_count() {
        return DWT->CYCCNT;
    }

    static uint32_t get_us() {
        return DWT->CYCCNT / (SystemCoreClock / 1000000);
    }

    static void delay_us(uint32_t us) {
        uint32_t start = DWT->CYCCNT;
        uint32_t cycles = us * (SystemCoreClock / 1000000);
        while ((DWT->CYCCNT - start) < cycles);
    }
    
    static bool check_timeout(uint32_t start_cycles, uint32_t timeout_us) {
        uint32_t elapsed = DWT->CYCCNT - start_cycles;
        uint32_t timeout_cycles = timeout_us * (SystemCoreClock / 1000000);
        return elapsed >= timeout_cycles;
    }
};

class CycleTimer {
public:
    CycleTimer() : start_cycles_(DWT->CYCCNT) {}
    
    void reset() {
        start_cycles_ = DWT->CYCCNT;
    }
    
    uint32_t elapsed_cycles() const {
        return DWT->CYCCNT - start_cycles_;
    }
    
    uint32_t elapsed_us() const {
        return elapsed_cycles() / (SystemCoreClock / 1000000);
    }
    
    bool check_timeout_us(uint32_t timeout_us) const {
        return elapsed_us() >= timeout_us;
    }
    
    bool check_timeout_cycles(uint32_t timeout_cycles) const {
        return elapsed_cycles() >= timeout_cycles;
    }
    
private:
    uint32_t start_cycles_;
};

}
