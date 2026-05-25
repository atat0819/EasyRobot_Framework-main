#include "TestFramework.hpp"
#include "../Core/DWT.hpp"

namespace ER {
namespace Test {

void test_dwt_init() {
    TEST_START("DWT Initialization");
    
    DWTCounter::init();
    
    TEST_ASSERT((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0, "DWT is enabled after init");
    
    TEST_END();
}

void test_dwt_cycle_count() {
    TEST_START("DWT Cycle Counter");
    
    DWTCounter::init();
    
    uint32_t cycles1 = DWTCounter::get_cycle_count();
    
    for (volatile int i = 0; i < 100; i++) {
        __asm__ volatile("nop");
    }
    
    uint32_t cycles2 = DWTCounter::get_cycle_count();
    
    TEST_ASSERT(cycles2 > cycles1, "Cycle counter increments");
    TEST_ASSERT(cycles2 - cycles1 >= 100, "Cycle count reflects executed instructions");
    
    TEST_END();
}

void test_dwt_us_timer() {
    TEST_START("DWT Microsecond Timer");
    
    DWTCounter::init();
    
    uint32_t start_us = DWTCounter::get_us();
    
    for (volatile int i = 0; i < 10000; i++) {
        __asm__ volatile("nop");
    }
    
    uint32_t end_us = DWTCounter::get_us();
    
    TEST_ASSERT(end_us >= start_us, "Microsecond counter is non-decreasing");
    
    uint32_t elapsed = end_us - start_us;
    TEST_ASSERT(elapsed > 0, "Time elapsed is positive");
    
    TEST_END();
}

void test_dwt_timeout_check() {
    TEST_START("DWT Timeout Check");
    
    DWTCounter::init();
    
    uint32_t start = DWTCounter::get_cycle_count();
    
    TEST_ASSERT_FALSE(DWTCounter::check_timeout(start, 1000), 
                      "Timeout not reached immediately");
    
    for (volatile int i = 0; i < 100000; i++) {
        __asm__ volatile("nop");
    }
    
    TEST_ASSERT(DWTCounter::check_timeout(start, 10), 
                "Timeout reached after delay");
    
    TEST_END();
}

void test_dwt_reset() {
    TEST_START("DWT Reset");
    
    DWTCounter::init();
    
    for (volatile int i = 0; i < 1000; i++) {
        __asm__ volatile("nop");
    }
    
    uint32_t before_reset = DWTCounter::get_cycle_count();
    TEST_ASSERT(before_reset > 0, "Cycles counted before reset");
    
    CycleTimer timer;
    uint32_t after_reset = timer.elapsed_cycles();
    
    TEST_ASSERT(after_reset < before_reset, "Timer starts from zero");
    
    TEST_END();
}

void test_dwt_delay() {
    TEST_START("DWT Delay Function");
    
    DWTCounter::init();
    
    uint32_t start = DWTCounter::get_us();
    
    DWTCounter::delay_us(100);
    
    uint32_t end = DWTCounter::get_us();
    uint32_t elapsed = end - start;
    
    TEST_ASSERT(elapsed >= 100, "Delay at least 100us");
    TEST_ASSERT(elapsed < 200, "Delay not excessive (within 200us)");
    
    TEST_END();
}

void run_dwt_tests() {
    test_dwt_init();
    test_dwt_cycle_count();
    test_dwt_us_timer();
    test_dwt_timeout_check();
    test_dwt_reset();
    test_dwt_delay();
}

}
}
