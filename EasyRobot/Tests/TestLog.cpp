#include "TestFramework.hpp"
#include "Core/EasyLog.hpp"
#include "Core/LockFreeQueue.hpp"
#include "Core/DWT.hpp"
#include <cstdio>



namespace ER {
namespace Test {

static void clear_log_queue() {
    LogPacket pkt;
    while (EasyLog::instance().pop(pkt)) {}
}

void run_log_tests() {
    TEST_START("Log System Tests");
    
    DWTCounter::init();
    
    {
        LogPacket pkt{};
        TEST_ASSERT_EQ_UINT(30, sizeof(LogPacket), "LogPacket size is 30 bytes");
        TEST_ASSERT_EQ_UINT(0, pkt.timestamp, "LogPacket default timestamp is 0");
        TEST_ASSERT_NULL(pkt.fmt_ptr, "LogPacket default fmt_ptr is null");
    }
    
    {
        SPSCQueue<int, 16> queue;
        TEST_ASSERT(queue.empty(), "Queue is empty initially");
        TEST_ASSERT_EQ_UINT(0, queue.size(), "Queue size is 0 initially");
        
        TEST_ASSERT(queue.push(42), "Push succeeds");
        TEST_ASSERT_FALSE(queue.empty(), "Queue is not empty after push");
        TEST_ASSERT_EQ_UINT(1, queue.size(), "Queue size is 1 after push");
        
        int val = 0;
        TEST_ASSERT(queue.pop(val), "Pop succeeds");
        TEST_ASSERT_EQ(42, val, "Popped value is correct");
        TEST_ASSERT(queue.empty(), "Queue is empty after pop");
    }
    
    {
        SPSCQueue<LogPacket, LOG_QUEUE_SIZE> queue;
        LogPacket pkt{};
        pkt.timestamp = 12345;
        pkt.fmt_ptr = "Test message";
        pkt.level = LogLevel::Info;
        pkt.arg_count = 0;
        
        TEST_ASSERT(queue.push(pkt), "Push LogPacket succeeds");
        
        LogPacket out{};
        TEST_ASSERT(queue.pop(out), "Pop LogPacket succeeds");
        TEST_ASSERT_EQ_UINT(12345, out.timestamp, "Timestamp preserved");
        TEST_ASSERT_NOT_NULL(out.fmt_ptr, "Format string pointer preserved");
    }
    
    {
        EasyLog::instance();
        clear_log_queue();
        
        uint32_t start_cycles = DWTCounter::get_cycle_count();
        LOG_INFO("Test message");
        uint32_t cycles = DWTCounter::get_cycle_count() - start_cycles;
        
        TEST_ASSERT(cycles < 1000, "LOG_INFO takes less than 1000 cycles");
        
        LogPacket pkt;
        TEST_ASSERT(EasyLog::instance().pop(pkt), "Log packet in queue");
        TEST_ASSERT_NOT_NULL(pkt.fmt_ptr, "Format string stored");
    }
    
    {
        EasyLog::instance();
        clear_log_queue();
        
        uint32_t start_cycles = DWTCounter::get_cycle_count();
        LOG_INFO("Value: %d, Float: %d", 42, 100);
        uint32_t cycles = DWTCounter::get_cycle_count() - start_cycles;
        
        TEST_ASSERT(cycles < 2000, "LOG_INFO with args takes less than 2000 cycles");
        
        LogPacket pkt;
        TEST_ASSERT(EasyLog::instance().pop(pkt), "Log packet with args in queue");
        TEST_ASSERT_EQ_UINT(2, pkt.arg_count, "Arg count is 2");
    }
    
    {
        EasyLog::instance();
        
        char buf[256];
        LogPacket pkt{};
        pkt.timestamp = 1000;
        pkt.fmt_ptr = "Hello World";
        pkt.level = LogLevel::Info;
        pkt.arg_count = 0;
        
        EasyLog::instance().format_and_send(pkt, buf, sizeof(buf));
        
        TEST_ASSERT(buf[0] != '\0', "Format produces output");
    }
    
    {
        EasyLog::instance();
        
        char buf[256];
        LogPacket pkt{};
        pkt.timestamp = 2000;
        pkt.fmt_ptr = "Value: %d";
        pkt.level = LogLevel::Warn;
        pkt.arg_count = 1;
        pkt.arg_sizes[0] = 4;
        int val = 123;
        memcpy(pkt.payload, &val, 4);
        
        EasyLog::instance().format_and_send(pkt, buf, sizeof(buf));
        
        TEST_ASSERT(buf[0] != '\0', "Format with args produces output");
    }
    
    {
        TEST_ASSERT_NOT_NULL(level_to_string(LogLevel::Debug), "Debug level string");
        TEST_ASSERT_NOT_NULL(level_to_string(LogLevel::Info), "Info level string");
        TEST_ASSERT_NOT_NULL(level_to_string(LogLevel::Warn), "Warn level string");
        TEST_ASSERT_NOT_NULL(level_to_string(LogLevel::Error), "Error level string");
        TEST_ASSERT_NOT_NULL(level_to_string(LogLevel::Fatal), "Fatal level string");
    }
    
    TEST_END();
}

void run_log_performance_tests() {
    LOG_I("");
    LOG_I("========================================");
    LOG_I("   EasyLog Performance Benchmark");
    LOG_I("========================================\r");
    
    DWTCounter::init();
    EasyLog::instance();
    clear_log_queue();
    
    constexpr uint32_t CPU_FREQ = 168000000;
    constexpr int ITERATIONS = 100;
    
    LOG_I("--- Test 1: LOG_INFO (no args) ---");
    {
        uint32_t total_cycles = 0;
        uint32_t min_cycles = 0xFFFFFFFF;
        uint32_t max_cycles = 0;
        
        for (int i = 0; i < ITERATIONS; ++i) {
            clear_log_queue();
            
            uint32_t start_cycles = DWTCounter::get_cycle_count();
            LOG_INFO("Hello World");
            uint32_t cycles = DWTCounter::get_cycle_count() - start_cycles;
            
            total_cycles += cycles;
            if (cycles < min_cycles) min_cycles = cycles;
            if (cycles > max_cycles) max_cycles = cycles;
        }
        
        uint32_t avg_cycles = total_cycles / ITERATIONS;
        float avg_us = (float)avg_cycles / (CPU_FREQ / 1000000.0f);
        float min_us = (float)min_cycles / (CPU_FREQ / 1000000.0f);
        float max_us = (float)max_cycles / (CPU_FREQ / 1000000.0f);
        
        LOG_I("  Iterations: %d", ITERATIONS);
        LOG_I("  Avg: %lu cycles (%.2f us)", avg_cycles, avg_us);
        LOG_I("  Min: %lu cycles (%.2f us)", min_cycles, min_us);
        LOG_I("  Max: %lu cycles (%.2f us)", max_cycles, max_us);
    }
    
    LOG_I("\r\n--- Test 2: LOG_INFO (1 arg) ---");
    {
        uint32_t total_cycles = 0;
        uint32_t min_cycles = 0xFFFFFFFF;
        uint32_t max_cycles = 0;
        
        for (int i = 0; i < ITERATIONS; ++i) {
            clear_log_queue();
            
            uint32_t start_cycles = DWTCounter::get_cycle_count();
            LOG_INFO("Value: %d", 42);
            uint32_t cycles = DWTCounter::get_cycle_count() - start_cycles;
            
            total_cycles += cycles;
            if (cycles < min_cycles) min_cycles = cycles;
            if (cycles > max_cycles) max_cycles = cycles;
        }
        
        uint32_t avg_cycles = total_cycles / ITERATIONS;
        float avg_us = (float)avg_cycles / (CPU_FREQ / 1000000.0f);
        float min_us = (float)min_cycles / (CPU_FREQ / 1000000.0f);
        float max_us = (float)max_cycles / (CPU_FREQ / 1000000.0f);
        
        LOG_I("  Iterations: %d", ITERATIONS);
        LOG_I("  Avg: %lu cycles (%.2f us)", avg_cycles, avg_us);
        LOG_I("  Min: %lu cycles (%.2f us)", min_cycles, min_us);
        LOG_I("  Max: %lu cycles (%.2f us)", max_cycles, max_us);
    }
    
    LOG_I("\r\n--- Test 3: LOG_INFO (2 args) ---");
    {
        uint32_t total_cycles = 0;
        uint32_t min_cycles = 0xFFFFFFFF;
        uint32_t max_cycles = 0;
        
        for (int i = 0; i < ITERATIONS; ++i) {
            clear_log_queue();
            
            uint32_t start_cycles = DWTCounter::get_cycle_count();
            LOG_INFO("A: %d, B: %d", 42, 100);
            uint32_t cycles = DWTCounter::get_cycle_count() - start_cycles;
            
            total_cycles += cycles;
            if (cycles < min_cycles) min_cycles = cycles;
            if (cycles > max_cycles) max_cycles = cycles;
        }
        
        uint32_t avg_cycles = total_cycles / ITERATIONS;
        float avg_us = (float)avg_cycles / (CPU_FREQ / 1000000.0f);
        float min_us = (float)min_cycles / (CPU_FREQ / 1000000.0f);
        float max_us = (float)max_cycles / (CPU_FREQ / 1000000.0f);
        
        LOG_I("  Iterations: %d", ITERATIONS);
        LOG_I("  Avg: %lu cycles (%.2f us)", avg_cycles, avg_us);
        LOG_I("  Min: %lu cycles (%.2f us)", min_cycles, min_us);
        LOG_I("  Max: %lu cycles (%.2f us)", max_cycles, max_us);
    }
    
    LOG_I("\r\n--- Test 4: LOG_INFO (4 args) ---");
    {
        uint32_t total_cycles = 0;
        uint32_t min_cycles = 0xFFFFFFFF;
        uint32_t max_cycles = 0;
        
        for (int i = 0; i < ITERATIONS; ++i) {
            clear_log_queue();
            
            uint32_t start_cycles = DWTCounter::get_cycle_count();
            LOG_INFO("A:%d B:%d C:%d D:%d", 1, 2, 3, 4);
            uint32_t cycles = DWTCounter::get_cycle_count() - start_cycles;
            
            total_cycles += cycles;
            if (cycles < min_cycles) min_cycles = cycles;
            if (cycles > max_cycles) max_cycles = cycles;
        }
        
        uint32_t avg_cycles = total_cycles / ITERATIONS;
        float avg_us = (float)avg_cycles / (CPU_FREQ / 1000000.0f);
        float min_us = (float)min_cycles / (CPU_FREQ / 1000000.0f);
        float max_us = (float)max_cycles / (CPU_FREQ / 1000000.0f);
        
        LOG_I("  Iterations: %d", ITERATIONS);
        LOG_I("  Avg: %lu cycles (%.2f us)", avg_cycles, avg_us);
        LOG_I("  Min: %lu cycles (%.2f us)", min_cycles, min_us);
        LOG_I("  Max: %lu cycles (%.2f us)", max_cycles, max_us);
    }
    
    LOG_I("\r\n--- Test 5: snprintf (baseline comparison) ---");
    {
        char buf[128];
        uint32_t total_cycles = 0;
        uint32_t min_cycles = 0xFFFFFFFF;
        uint32_t max_cycles = 0;
        
        for (int i = 0; i < ITERATIONS; ++i) {
            uint32_t start_cycles = DWTCounter::get_cycle_count();
            snprintf(buf, sizeof(buf), "Value: %d, Temp: %d", 42, 100);
            uint32_t cycles = DWTCounter::get_cycle_count() - start_cycles;
            
            total_cycles += cycles;
            if (cycles < min_cycles) min_cycles = cycles;
            if (cycles > max_cycles) max_cycles = cycles;
        }
        
        uint32_t avg_cycles = total_cycles / ITERATIONS;
        float avg_us = (float)avg_cycles / (CPU_FREQ / 1000000.0f);
        float min_us = (float)min_cycles / (CPU_FREQ / 1000000.0f);
        float max_us = (float)max_cycles / (CPU_FREQ / 1000000.0f);
        
        LOG_I("  Iterations: %d", ITERATIONS);
        LOG_I("  Avg: %lu cycles (%.2f us)", avg_cycles, avg_us);
        LOG_I("  Min: %lu cycles (%.2f us)", min_cycles, min_us);
        LOG_I("  Max: %lu cycles (%.2f us)", max_cycles, max_us);
    }
    
    LOG_I("\r\n--- Test 6: Queue Push Only ---");
    {
        LogPacket pkt{};
        pkt.timestamp = 0;
        pkt.fmt_ptr = "Test";
        pkt.level = LogLevel::Info;
        pkt.arg_count = 0;
        
        uint32_t total_cycles = 0;
        uint32_t min_cycles = 0xFFFFFFFF;
        uint32_t max_cycles = 0;
        
        SPSCQueue<LogPacket, LOG_QUEUE_SIZE> test_queue;
        
        for (int i = 0; i < ITERATIONS; ++i) {
            uint32_t start_cycles = DWTCounter::get_cycle_count();
            test_queue.push(pkt);
            uint32_t cycles = DWTCounter::get_cycle_count() - start_cycles;
            
            total_cycles += cycles;
            if (cycles < min_cycles) min_cycles = cycles;
            if (cycles > max_cycles) max_cycles = cycles;
        }
        
        uint32_t avg_cycles = total_cycles / ITERATIONS;
        float avg_us = (float)avg_cycles / (CPU_FREQ / 1000000.0f);
        float min_us = (float)min_cycles / (CPU_FREQ / 1000000.0f);
        float max_us = (float)max_cycles / (CPU_FREQ / 1000000.0f);
        
        LOG_I("  Iterations: %d", ITERATIONS);
        LOG_I("  Avg: %lu cycles (%.2f us)", avg_cycles, avg_us);
        LOG_I("  Min: %lu cycles (%.2f us)", min_cycles, min_us);
        LOG_I("  Max: %lu cycles (%.2f us)", max_cycles, max_us);
    }
    
    LOG_I("\r\n========================================");
    LOG_I("   Performance Summary");
    LOG_I("========================================");
    LOG_I("EasyLog uses deferred formatting:");
    LOG_I("  - Frontend: Only packs data (~0.5us)");
    LOG_I("  - Backend: Formats in low-priority task");
    LOG_I("  - 1kHz loop impact: Minimal!");
    LOG_I("========================================\r");
}

}
}
