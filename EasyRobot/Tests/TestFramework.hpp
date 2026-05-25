#pragma once

#include "Types.hpp"
#include <cstdint>
#include <cstddef>
#include <cstdio>
#undef LOG_TAG
#define LOG_TAG "Test"
#include "../Core/EasyLog.hpp"




namespace ER {
namespace Test {

class TestRunner {
public:
    struct Result {
        uint32_t passed;
        uint32_t failed;
        uint32_t total;
    };

    static TestRunner& instance() {
        static TestRunner runner;
        return runner;
    }

    void start(const char* test_suite_name) {
        current_suite_ = test_suite_name;
        suite_passed_ = 0;
        suite_failed_ = 0;
        suite_total_ = 0;
        
        LOG_I("");
        LOG_I("========================================");
        LOG_I("Test Suite: %s", test_suite_name);
        LOG_I("========================================");
    }

    void assert_true(bool condition, const char* test_name, const char* detail = nullptr) {
        total_tests_++;
        suite_total_++;
        
        if (condition) {
            suite_passed_++;
            total_passed_++;
            LOG_I("  #PASS# %s", test_name);
        } else {
            suite_failed_++;
            total_failed_++;
            LOG_E("  #FAIL# %s", test_name);
            if (detail) {
                LOG_D("         Detail: %s", detail);
            }
        }
    }

    void assert_false(bool condition, const char* test_name, const char* detail = nullptr) {
        assert_true(!condition, test_name, detail);
    }

    void assert_equal(int32_t expected, int32_t actual, const char* test_name) {
        bool result = (expected == actual);
        if (result) {
            assert_true(true, test_name);
        } else {
            char buffer[64];
            snprintf(buffer, sizeof(buffer), "Expected: %ld, Got: %ld", 
                    (long)expected, (long)actual);
            assert_true(false, test_name, buffer);
        }
    }

    void assert_equal_uint(uint32_t expected, uint32_t actual, const char* test_name) {
        bool result = (expected == actual);
        if (result) {
            assert_true(true, test_name);
        } else {
            char buffer[64];
            snprintf(buffer, sizeof(buffer), "Expected: %lu, Got: %lu", 
                    (unsigned long)expected, (unsigned long)actual);
            assert_true(false, test_name, buffer);
        }
    }

    void assert_equal_float(float expected, float actual, float tolerance, const char* test_name) {
        bool result = ((actual >= expected - tolerance) && (actual <= expected + tolerance));
        if (result) {
            assert_true(true, test_name);
        } else {
            char buffer[64];
            snprintf(buffer, sizeof(buffer), "Expected: %.3f, Got: %.3f", expected, actual);
            assert_true(false, test_name, buffer);
        }
    }

    void assert_not_null(const void* ptr, const char* test_name) {
        assert_true(ptr != nullptr, test_name, "Pointer is null");
    }

    void assert_null(const void* ptr, const char* test_name) {
        assert_true(ptr == nullptr, test_name, "Pointer is not null");
    }

    void end() {
        LOG_I("----------------------------------------");
        LOG_I("Suite Result: %lu/%lu passed", 
                         (unsigned long)suite_passed_, (unsigned long)suite_total_);
        if (suite_failed_ > 0) {
            LOG_E("  #WARNING# %lu test(s) failed!", 
                             (unsigned long)suite_failed_);
        }
        LOG_I("========================================\r");
    }

    Result get_total_result() const {
        return Result{total_passed_, total_failed_, total_tests_};
    }

    void print_summary() {
        LOG_I("");
        LOG_I("########################################");
        LOG_I("#         TEST SUMMARY                 #");
        LOG_I("########################################");
        LOG_I("Total Tests:  %lu", (unsigned long)total_tests_);
        LOG_I("Passed:       %lu", (unsigned long)total_passed_);
        LOG_E("Failed:       %lu", (unsigned long)total_failed_);
        
        if (total_failed_ == 0) {
            LOG_I("");
            LOG_I("  *** ALL TESTS PASSED! ***");
        } else {
            LOG_I("");
            LOG_E("  !!! SOME TESTS FAILED !!!");
        }
        LOG_I("########################################\r");
    }

private:
    TestRunner() 
        : current_suite_(nullptr)
        , suite_passed_(0)
        , suite_failed_(0)
        , suite_total_(0)
        , total_passed_(0)
        , total_failed_(0)
        , total_tests_(0) 
    {}

    const char* current_suite_;
    uint32_t suite_passed_;
    uint32_t suite_failed_;
    uint32_t suite_total_;
    uint32_t total_passed_;
    uint32_t total_failed_;
    uint32_t total_tests_;
};

#define TEST_START(name) ER::Test::TestRunner::instance().start(name)
#define TEST_ASSERT(cond, name) ER::Test::TestRunner::instance().assert_true(cond, name, nullptr)
#define TEST_ASSERT_DETAIL(cond, name, detail) ER::Test::TestRunner::instance().assert_true(cond, name, detail)
#define TEST_ASSERT_FALSE(cond, name) ER::Test::TestRunner::instance().assert_false(cond, name, nullptr)
#define TEST_ASSERT_EQ(exp, act, name) ER::Test::TestRunner::instance().assert_equal(exp, act, name)
#define TEST_ASSERT_EQ_UINT(exp, act, name) ER::Test::TestRunner::instance().assert_equal_uint(exp, act, name)
#define TEST_ASSERT_FLOAT_EQ(exp, act, tol, name) ER::Test::TestRunner::instance().assert_equal_float(exp, act, tol, name)
#define TEST_ASSERT_NOT_NULL(ptr, name) ER::Test::TestRunner::instance().assert_not_null(ptr, name)
#define TEST_ASSERT_NULL(ptr, name) ER::Test::TestRunner::instance().assert_null(ptr, name)
#define TEST_END() ER::Test::TestRunner::instance().end()

void run_all_tests();
void run_event_tests();
void run_event_hook_tests();
void run_telemetry_tests();
void run_log_tests();
void run_log_performance_tests();
void test_fast_topic_throughput();
void test_global_variable_baseline();
void test_cpu_load_stress();

}
}
