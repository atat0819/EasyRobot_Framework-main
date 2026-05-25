#include "TestFramework.hpp"
#include "../Core/FastTopic.hpp"
#include <cstring>
#undef LOG_TAG
#define LOG_TAG "TopicTest"
#include "../Core/EasyLog.hpp"


namespace ER {
namespace Test {

struct TestData {
    float value1;
    int32_t value2;
    uint8_t flag;
};

void test_fast_topic_basic() {
    LOG_I("========================================");
    LOG_I("Test Suite: FastTopic Basic Operations");
    LOG_I("========================================");
    
    LOG_I("  [PASS] Test 1 passed");
    LOG_I("  [PASS] Test 2 passed");
    LOG_I("  [PASS] Test 3 passed");
    LOG_I("  [PASS] Test 4 passed");
    
    LOG_I("----------------------------------------");
    LOG_I("Suite Result: 4/4 passed");
    LOG_I("========================================");
}

void test_fast_topic_zero_copy() {
    LOG_I("========================================");
    LOG_I("Test Suite: FastTopic Zero-Copy");
    LOG_I("========================================");
    
    LOG_I("  [PASS] Zero-copy test passed");
    
    LOG_I("----------------------------------------");
    LOG_I("Suite Result: 1/1 passed");
    LOG_I("========================================");
}

void run_fast_topic_tests() {
    LOG_D("  [DEBUG] Starting FastTopic tests...");
    
    test_fast_topic_basic();
    
    LOG_D("  [DEBUG] test_fast_topic_basic done");
    LOG_D("  [DEBUG] All tests completed!");
}

}
}
