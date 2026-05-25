#include "TestFramework.hpp"
#include "../Core/Scheduler.hpp"
#include "../Core/BaseModule.hpp"

namespace ER {
namespace Test {

class TestModule : public BaseModule {
public:
    TestModule(const char* name, Frequency freq)
        : BaseModule(name, freq)
        , init_called(false)
        , update_count(0)
        , error_called(false)
        , last_error_code(0)
    {}

    bool on_init() override {
        init_called = true;
        transition_to(ModuleState::RUNNING);
        return true;
    }

    void on_update() override {
        update_count++;
    }

    void on_error(uint32_t error_code) override {
        error_called = true;
        last_error_code = error_code;
        BaseModule::on_error(error_code);
    }

    void reset() {
        init_called = false;
        update_count = 0;
        error_called = false;
        last_error_code = 0;
    }

    bool init_called;
    uint32_t update_count;
    bool error_called;
    uint32_t last_error_code;
};

void test_scheduler_singleton() {
    TEST_START("Scheduler Singleton Pattern");
    
    Scheduler& s1 = Scheduler::get_instance();
    Scheduler& s2 = Scheduler::get_instance();
    
    TEST_ASSERT(&s1 == &s2, "Singleton returns same instance");
    
    TEST_END();
}

void test_scheduler_module_registration() {
    TEST_START("Scheduler Module Registration");
    
    Scheduler& scheduler = Scheduler::get_instance();
    
    TestModule module1("TestModule1", Frequency::Freq_100Hz);
    TestModule module2("TestModule2", Frequency::Freq_1000Hz);
    
    scheduler.register_module(&module1);
    scheduler.register_module(&module2);
    
    const ModuleInfo& info1 = module1.get_info();
    const ModuleInfo& info2 = module2.get_info();
    
    TEST_ASSERT(info1.id != info2.id, "Modules get unique IDs");
    TEST_ASSERT(info1.frequency == Frequency::Freq_100Hz, "Module1 frequency correct");
    TEST_ASSERT(info2.frequency == Frequency::Freq_1000Hz, "Module2 frequency correct");
    
    TEST_END();
}

void test_scheduler_safe_mode() {
    TEST_START("Scheduler Safe Mode");
    
    Scheduler& scheduler = Scheduler::get_instance();
    
    scheduler.exit_safe_mode();
    TEST_ASSERT_FALSE(scheduler.is_safe_mode(), "Safe mode initially off");
    
    scheduler.enter_safe_mode();
    TEST_ASSERT(scheduler.is_safe_mode(), "Safe mode activated");
    
    scheduler.exit_safe_mode();
    TEST_ASSERT_FALSE(scheduler.is_safe_mode(), "Safe mode deactivated");
    
    TEST_END();
}

void test_scheduler_error_reporting() {
    TEST_START("Scheduler Error Reporting");
    
    Scheduler& scheduler = Scheduler::get_instance();
    
    ErrorInfo error1;
    error1.source_module = 1;
    error1.error_code = 0x01;
    error1.message = "Test error 1";
    error1.timestamp = 1000;
    
    scheduler.report_error(error1);
    
    size_t error_count = 0;
    const ErrorInfo* errors = scheduler.get_error_history(error_count);
    
    TEST_ASSERT(error_count >= 1, "Error recorded");
    TEST_ASSERT(errors[error_count - 1].error_code == 0x01, "Error code correct");
    
    ErrorInfo error2;
    error2.source_module = 2;
    error2.error_code = 0x02;
    error2.message = "Test error 2";
    error2.timestamp = 2000;
    
    scheduler.report_error(error2);
    
    errors = scheduler.get_error_history(error_count);
    TEST_ASSERT(error_count >= 2, "Multiple errors recorded");
    
    TEST_END();
}

void test_scheduler_tick() {
    TEST_START("Scheduler Tick Counter");
    
    Scheduler& scheduler = Scheduler::get_instance();
    
    uint32_t tick1 = scheduler.get_tick();
    
    for (volatile int i = 0; i < 1000; i++) {
        __asm__ volatile("nop");
    }
    
    uint32_t tick2 = scheduler.get_tick();
    
    TEST_ASSERT(tick2 >= tick1, "Tick is non-decreasing");
    
    TEST_END();
}

void test_module_lifecycle() {
    TEST_START("Module Lifecycle");
    
    TestModule module("LifecycleTest", Frequency::Freq_100Hz);
    
    TEST_ASSERT(module.state == ModuleState::UNINIT, 
                "Initial state is UNINIT");
    
    module.on_init();
    TEST_ASSERT(module.init_called, "on_init called");
    TEST_ASSERT(module.state == ModuleState::RUNNING, 
                "State is RUNNING after init");
    
    module.on_update();
    TEST_ASSERT_EQ(1, module.update_count, "Update count incremented");
    
    module.report_error(0x05, "Test error");
    TEST_ASSERT(module.error_called, "Error callback triggered");
    TEST_ASSERT_EQ(0x05, module.last_error_code, "Error code passed correctly");
    
    TEST_END();
}

void test_module_state_transitions() {
    TEST_START("Module State Transitions");
    
    TestModule module("StateTest", Frequency::Freq_100Hz);
    
    module.transition_to(ModuleState::RUNNING);
    TEST_ASSERT(module.state == ModuleState::RUNNING, "State set to RUNNING");
    TEST_ASSERT(module.is_running(), "is_running returns true");
    
    module.set_error(0x01);
    TEST_ASSERT(module.has_error(), "has_error returns true");
    TEST_ASSERT(module.state == ModuleState::ERROR, "State is ERROR");
    
    module.transition_to(ModuleState::STOPPED);
    TEST_ASSERT(module.state == ModuleState::STOPPED, "State set to STOPPED");
    
    TEST_END();
}

void test_module_info() {
    TEST_START("Module Info");
    
    TestModule module("InfoTest", Frequency::Freq_500Hz);
    
    const ModuleInfo& info = module.get_info();
    
    TEST_ASSERT(info.name != nullptr, "Name is not null");
    TEST_ASSERT(info.frequency == Frequency::Freq_500Hz, "Frequency is correct");
    TEST_ASSERT(info.id != 0, "Module ID is assigned");
    
    TEST_END();
}

void run_scheduler_tests() {
    test_scheduler_singleton();
    test_scheduler_module_registration();
    test_scheduler_safe_mode();
    test_scheduler_error_reporting();
    test_scheduler_tick();
    test_module_lifecycle();
    test_module_state_transitions();
    test_module_info();
}

}
}
