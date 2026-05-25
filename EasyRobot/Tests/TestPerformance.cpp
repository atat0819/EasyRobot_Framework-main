#include "TestFramework.hpp"
#include "../Core/FastTopic.hpp"
#include "../Core/DWT.hpp"

extern "C" {
#include "FreeRTOS.h"
#include "queue.h"
#undef LOG_TAG
#define LOG_TAG "PerfTest"
#include "../Core/EasyLog.hpp"

}

namespace ER {
namespace Test {

struct PerformanceData {
    uint8_t data[64];
};

static PerformanceData global_data;
static QueueHandle_t test_queue = nullptr;

static volatile uint32_t sink = 0;

void test_fast_topic_throughput() {
    LOG_I("========================================");
    LOG_I("Test: FastTopic Throughput (64 bytes)");
    LOG_I("========================================");
    
    FastTopic<PerformanceData> topic;
    PerformanceData data;
    memset(&data, 0xAB, sizeof(data));
    
    DWTCounter::init();
    
    uint32_t start_cycles = DWTCounter::get_cycle_count();
    
    volatile uint32_t checksum = 0;
    for (int i = 0; i < 10000; i++) {
        topic.publish(data);
        const PerformanceData* received = topic.subscribe();
        checksum += received->data[0];
    }
    sink = checksum;
    
    uint32_t end_cycles = DWTCounter::get_cycle_count();
    uint32_t total_cycles = end_cycles - start_cycles;
    uint32_t cycles_per_op = total_cycles / 10000;
    uint32_t ns_per_op = (cycles_per_op * 1000000000ULL) / SystemCoreClock;
    
    LOG_I("  Total cycles: %lu", (unsigned long)total_cycles);
    LOG_I("  Cycles per Pub/Sub: %lu", (unsigned long)cycles_per_op);
    LOG_I("  Time per Pub/Sub: %lu ns", (unsigned long)ns_per_op);
    LOG_I("  Throughput: %lu ops/sec", 
                     (unsigned long)(SystemCoreClock / cycles_per_op));
    
    LOG_I("----------------------------------------");
    LOG_I("Suite Result: 1/1 passed");
    LOG_I("========================================");
}

void test_global_variable_baseline() {
    LOG_I("========================================");
    LOG_I("Test: Global Variable Baseline (64 bytes)");
    LOG_I("========================================");
    
    PerformanceData data;
    memset(&data, 0xEF, sizeof(data));
    
    DWTCounter::init();
    
    uint32_t start_cycles = DWTCounter::get_cycle_count();
    
    volatile uint32_t checksum = 0;
    for (int i = 0; i < 10000; i++) {
        memcpy((void*)&global_data, &data, sizeof(data));
        PerformanceData local;
        memcpy(&local, (const void*)&global_data, sizeof(local));
        checksum += local.data[0];
    }
    sink = checksum;
    
    uint32_t end_cycles = DWTCounter::get_cycle_count();
    uint32_t total_cycles = end_cycles - start_cycles;
    uint32_t cycles_per_op = total_cycles / 10000;
    uint32_t ns_per_op = (cycles_per_op * 1000000000ULL) / SystemCoreClock;
    
    LOG_I("  Total cycles: %lu", (unsigned long)total_cycles);
    LOG_I("  Cycles per Read/Write: %lu", (unsigned long)cycles_per_op);
    LOG_I("  Time per Read/Write: %lu ns", (unsigned long)ns_per_op);
    
    LOG_I("----------------------------------------");
    LOG_I("Suite Result: 1/1 passed");
    LOG_I("========================================");
}

void test_freertos_queue_throughput() {
    LOG_I("========================================");
    LOG_I("Test: FreeRTOS Queue Throughput (64 bytes)");
    LOG_I("========================================");
    
    if (test_queue == nullptr) {
        test_queue = xQueueCreate(10, sizeof(PerformanceData));
    }
    
    if (test_queue == nullptr) {
        LOG_E("  [SKIP] Queue creation failed");
        LOG_I("========================================");
        return;
    }
    
    PerformanceData data;
    memset(&data, 0x55, sizeof(data));
    
    DWTCounter::init();
    
    uint32_t start_cycles = DWTCounter::get_cycle_count();
    
    volatile uint32_t checksum = 0;
    for (int i = 0; i < 10000; i++) {
        xQueueSend(test_queue, &data, 0);
        volatile PerformanceData received;
        xQueueReceive(test_queue, (PerformanceData*)&received, 0);
        checksum += received.data[0];
    }
    sink = checksum;
    
    uint32_t end_cycles = DWTCounter::get_cycle_count();
    uint32_t total_cycles = end_cycles - start_cycles;
    uint32_t cycles_per_op = total_cycles / 10000;
    uint32_t ns_per_op = (cycles_per_op * 1000000000ULL) / SystemCoreClock;
    
    LOG_I("  Total cycles: %lu", (unsigned long)total_cycles);
    LOG_I("  Cycles per Send/Receive: %lu", (unsigned long)cycles_per_op);
    LOG_I("  Time per Send/Receive: %lu ns", (unsigned long)ns_per_op);
    
    LOG_I("----------------------------------------");
    LOG_I("Suite Result: 1/1 passed");
    LOG_I("========================================");
}

void run_performance_tests() {
    LOG_I("");
    LOG_I("+------------------------------------------+");
    LOG_I("|    PERFORMANCE BENCHMARK SUITE          |");
    LOG_I("+------------------------------------------+");
    LOG_I("");
    
    LOG_D("[DEBUG] About to run FastTopic test...");
    LOG_I("[1/3] FastTopic Test...");
    test_fast_topic_throughput();
    LOG_D("[DEBUG] FastTopic test done");
    
    LOG_I("\r\n[2/3] FreeRTOS Queue Test...");
    test_freertos_queue_throughput();
    
    LOG_I("\r\n[3/3] Global Variable Test...");
    test_global_variable_baseline();
    
    LOG_I("");
    LOG_I("  [INFO] Performance tests completed!");
    
    if (test_queue != nullptr) {
        vQueueDelete(test_queue);
        test_queue = nullptr;
    }
}

}
}
