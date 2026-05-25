#include "TestFramework.hpp"
#include "../Core/CPUMonitor.hpp"
#include "../Core/DWT.hpp"

extern "C" {
#include "FreeRTOS.h"
#include "task.h"
#undef LOG_TAG
#define LOG_TAG "WCET"
#include "../Core/EasyLog.hpp"

}

namespace ER {
namespace Test {

static LoadTestModule* load_test_1khz = nullptr;
static LoadTestModule* load_test_100hz = nullptr;
static LoadTestModule* load_test_10hz = nullptr;

static volatile uint32_t report_counter = 0;

void test_wcet_init() {
    LOG_I("========================================");
    LOG_I("Test: WCET & CPU Load Test");
    LOG_I("========================================");
    
    CPUMonitor::instance().init();
    
    load_test_1khz = new LoadTestModule("Load_1kHz", Frequency::Freq_1000Hz, 50);
    load_test_100hz = new LoadTestModule("Load_100Hz", Frequency::Freq_100Hz, 200);
    load_test_10hz = new LoadTestModule("Load_10Hz", Frequency::Freq_10Hz, 500);
    
    load_test_1khz->on_init();
    load_test_100hz->on_init();
    load_test_10hz->on_init();
    
    LOG_I("  Load test modules initialized");
    LOG_I("  Running for 5 seconds...");
    LOG_I("----------------------------------------");
}

void test_wcet_run_iteration() {
    load_test_1khz->on_update();
    
    report_counter++;
    if (report_counter % 1000 == 0) {
        load_test_100hz->on_update();
    }
    if (report_counter % 10000 == 0) {
        load_test_10hz->on_update();
    }
    
    if (report_counter % 5000 == 0) {
        CPUMonitor::instance().calculate_cpu_usage();
        CPUMonitor::instance().report();
    }
}

void test_wcet_final_report() {
    LOG_I("\r\n========================================");
    LOG_I("Final WCET Report");
    LOG_I("========================================");
    
    LOG_I("  1kHz Max WCET: %lu cycles", 
        (unsigned long)load_test_1khz->get_max_wcet());
    LOG_I("  100Hz Max WCET: %lu cycles", 
        (unsigned long)load_test_100hz->get_max_wcet());
    LOG_I("  10Hz Max WCET: %lu cycles", 
        (unsigned long)load_test_10hz->get_max_wcet());
    
    uint32_t budget_1khz = SystemCoreClock / 1000;
    LOG_I("\r\n  1kHz Budget: %lu cycles", 
        (unsigned long)budget_1khz);
    LOG_I("  1kHz Usage: %lu%%", 
        (unsigned long)(load_test_1khz->get_max_wcet() * 100 / budget_1khz));
    
    LOG_I("========================================");
}

void test_cpu_load_stress() {
    LOG_I("\r\n========== CPU LOAD STRESS TEST ==========");
    
    CPUMonitor::instance().init();
    
    LoadTestModule stress_test("Stress_1kHz", Frequency::Freq_1000Hz, 100);
    stress_test.on_init();
    
    LOG_I("\r\n[Phase 1] Light Load (100 iterations)");
    stress_test.set_compute_iterations(100);
    for (int i = 0; i < 1000; i++) {
        stress_test.on_update();
    }
    LOG_I("  WCET: %lu cycles", 
        (unsigned long)stress_test.get_max_wcet());
    
    LOG_I("\r\n[Phase 2] Medium Load (300 iterations)");
    stress_test.set_compute_iterations(300);
    for (int i = 0; i < 1000; i++) {
        stress_test.on_update();
    }
    LOG_I("  WCET: %lu cycles", 
        (unsigned long)stress_test.get_max_wcet());
    
    LOG_I("\r\n[Phase 3] High Load (500 iterations)");
    stress_test.set_compute_iterations(500);
    for (int i = 0; i < 1000; i++) {
        stress_test.on_update();
    }
    LOG_I("  WCET: %lu cycles", 
        (unsigned long)stress_test.get_max_wcet());
    
    LOG_I("\r\n[Phase 4] Very High Load (700 iterations)");
    stress_test.set_compute_iterations(700);
    for (int i = 0; i < 1000; i++) {
        stress_test.on_update();
    }
    LOG_I("  WCET: %lu cycles", 
        (unsigned long)stress_test.get_max_wcet());
    
    LOG_I("\r\n[Phase 5] Extreme Load (900 iterations)");
    stress_test.set_compute_iterations(900);
    for (int i = 0; i < 1000; i++) {
        stress_test.on_update();
    }
    LOG_I("  WCET: %lu cycles", 
        (unsigned long)stress_test.get_max_wcet());
    
    uint32_t budget = SystemCoreClock / 1000;
    uint32_t usage_percent = stress_test.get_max_wcet() * 100 / budget;
    
    LOG_I("\r\n[Result]");
    LOG_I("  1kHz Budget: %lu cycles (1ms)", (unsigned long)budget);
    LOG_I("  Max WCET:    %lu cycles", 
        (unsigned long)stress_test.get_max_wcet());
    LOG_I("  Usage:       %lu%%", usage_percent);
    
    if (usage_percent > 90) {
        LOG_E("  [CRITICAL] CPU overload imminent!");
    } else if (usage_percent > 70) {
        LOG_W("  [WARNING] High CPU usage!");
    } else {
        LOG_I("  [OK] CPU usage within limits");
    }
    
    LOG_I("========================================");
}

void run_wcet_tests() {
    test_cpu_load_stress();
}

}
}
