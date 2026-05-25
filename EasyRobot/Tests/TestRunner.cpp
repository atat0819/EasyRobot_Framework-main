#include "TestFramework.hpp"
#include "TestFastTopic.cpp"
#include "TestScheduler.cpp"
#include "TestDWT.cpp"
#include "TestPerformance.cpp"
#include "TestWCET.cpp"
#include "TestLog.cpp"
#undef LOG_TAG
#define LOG_TAG "TestRunner"
#include "../Core/EasyLog.hpp"


namespace ER {
namespace Test {

void run_all_tests() {
    LOG_I("");
    LOG_I("╔════════════════════════════════════════╗");
    LOG_I("║   EasyRobot Unit Test Suite v1.0      ║");
    LOG_I("║   Target: STM32F407 @ 168MHz          ║");
    LOG_I("╚════════════════════════════════════════╝");
    LOG_I("");
    
    LOG_I("[Phase 1] FastTopic Zero-Copy Bus Tests");
    LOG_I("────────────────────────────────────────");
    run_fast_topic_tests();
    
    LOG_I("[Phase 2] Scheduler & Module Tests");
    LOG_I("────────────────────────────────────────");
    run_scheduler_tests();
    
    LOG_I("[Phase 3] DWT Timer Tests");
    LOG_I("────────────────────────────────────────");
    run_dwt_tests();
    
    LOG_I("[Phase 4] Performance Benchmark Tests");
    LOG_I("────────────────────────────────────────");
    run_performance_tests();
    
    LOG_I("[Phase 5] Log System Tests");
    LOG_I("────────────────────────────────────────");
    run_log_tests();
    
    run_log_performance_tests();
    
    TestRunner::instance().print_summary();
}

}
}
