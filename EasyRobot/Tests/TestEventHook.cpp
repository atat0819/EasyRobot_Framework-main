#include "TestFramework.hpp"
#include "../Core/EventHook.hpp"
#include "../Core/EventDispatcher.hpp"
#include "../Core/DWT.hpp"
#undef LOG_TAG
#define LOG_TAG "EventHook"
#include "../Core/EasyLog.hpp"




namespace ER {
namespace Test {

class MockMotorModule {
public:
    int motor_offline_count = 0;
    uint8_t last_motor_id = 0;
    uint32_t last_error_code = 0;
    
    void on_event(const Evt_MotorOffline& evt) {
        motor_offline_count++;
        last_motor_id = evt.motor_id;
        last_error_code = evt.error_code;
    }
};

class MockUIModule {
public:
    int ui_cmd_count = 0;
    uint8_t last_cmd = 0;
    uint32_t last_val = 0;
    
    void on_event(const Evt_UICommand& evt) {
        ui_cmd_count++;
        last_cmd = evt.cmd;
        last_val = evt.val;
    }
};

class MockChassisModule {
public:
    int impact_count = 0;
    int motor_offline_count = 0;
    float last_force = 0.0f;
    
    void on_event(const Evt_ChassisImpact& evt) {
        impact_count++;
        last_force = evt.impact_force;
    }
    
    void on_event(const Evt_MotorOffline& evt) {
        motor_offline_count++;
        (void)evt;
    }
};

class EmptyModule {
public:
};

static void test_sfinae_detection() {
    TEST_START("SFINAE Detection");
    
    constexpr bool motor_has_offline = detail::has_on_event_v<MockMotorModule, Evt_MotorOffline>;
    constexpr bool motor_has_uicmd = detail::has_on_event_v<MockMotorModule, Evt_UICommand>;
    constexpr bool ui_has_uicmd = detail::has_on_event_v<MockUIModule, Evt_UICommand>;
    constexpr bool ui_has_offline = detail::has_on_event_v<MockUIModule, Evt_MotorOffline>;
    constexpr bool chassis_has_impact = detail::has_on_event_v<MockChassisModule, Evt_ChassisImpact>;
    constexpr bool chassis_has_offline = detail::has_on_event_v<MockChassisModule, Evt_MotorOffline>;
    constexpr bool empty_has_offline = detail::has_on_event_v<EmptyModule, Evt_MotorOffline>;
    constexpr bool empty_has_uicmd = detail::has_on_event_v<EmptyModule, Evt_UICommand>;
    
    TEST_ASSERT(motor_has_offline, "MockMotorModule has on_event(MotorOffline)");
    TEST_ASSERT(!motor_has_uicmd, "MockMotorModule does NOT have on_event(UICommand)");
    
    TEST_ASSERT(ui_has_uicmd, "MockUIModule has on_event(UICommand)");
    TEST_ASSERT(!ui_has_offline, "MockUIModule does NOT have on_event(MotorOffline)");
    
    TEST_ASSERT(chassis_has_impact, "MockChassisModule has on_event(ChassisImpact)");
    TEST_ASSERT(chassis_has_offline, "MockChassisModule has on_event(MotorOffline)");
    
    TEST_ASSERT(!empty_has_offline, "EmptyModule has no event handlers");
    TEST_ASSERT(!empty_has_uicmd, "EmptyModule has no event handlers");
    
    TEST_END();
}

static void test_single_module_dispatch() {
    TEST_START("Single Module Dispatch");
    
    MockMotorModule motor;
    
    Evt_MotorOffline evt{0x01, 0xDEAD};
    dispatch_single_module(motor, evt);
    
    TEST_ASSERT_EQ(1, motor.motor_offline_count, "Handler called once");
    TEST_ASSERT_EQ_UINT(0x01, motor.last_motor_id, "Motor ID correct");
    TEST_ASSERT_EQ_UINT(0xDEAD, motor.last_error_code, "Error code correct");
    
    dispatch_single_module(motor, evt);
    TEST_ASSERT_EQ(2, motor.motor_offline_count, "Handler called twice");
    
    TEST_END();
}

static void test_tuple_dispatch() {
    TEST_START("Tuple Dispatch");
    
    MockMotorModule motor;
    MockUIModule ui;
    MockChassisModule chassis;
    
    auto modules = std::tie(motor, ui, chassis);
    
    Evt_MotorOffline motor_evt{0x05, 0x1234};
    Publish_Event(motor_evt, modules);
    
    TEST_ASSERT_EQ(1, motor.motor_offline_count, "Motor module received event");
    TEST_ASSERT_EQ(1, chassis.motor_offline_count, "Chassis also handles MotorOffline");
    TEST_ASSERT_EQ(0, ui.ui_cmd_count, "UI module not affected");
    
    Evt_UICommand ui_evt{0x10, 999};
    Publish_Event(ui_evt, modules);
    
    TEST_ASSERT_EQ(1, ui.ui_cmd_count, "UI module received UICommand");
    TEST_ASSERT_EQ_UINT(0x10, ui.last_cmd, "UI cmd correct");
    TEST_ASSERT_EQ_UINT(999, ui.last_val, "UI val correct");
    
    TEST_END();
}

static void test_empty_module_zero_overhead() {
    TEST_START("Empty Module Zero Overhead");
    
    EmptyModule empty;
    MockMotorModule motor;
    
    auto modules = std::tie(empty, motor);
    
    Evt_MotorOffline evt{0x01, 0};
    Publish_Event(evt, modules);
    
    TEST_ASSERT_EQ(1, motor.motor_offline_count, "Motor still received event");
    
    TEST_END();
}

static void test_publish_helpers() {
    TEST_START("Publish Helper Functions");
    
    MockMotorModule motor;
    MockUIModule ui;
    MockChassisModule chassis;
    
    auto modules = std::tie(motor, ui, chassis);
    
    Publish_MotorOffline(modules, 0x01, 0x02);
    TEST_ASSERT_EQ(1, motor.motor_offline_count, "Publish_MotorOffline works");
    TEST_ASSERT_EQ_UINT(0x01, motor.last_motor_id, "Motor ID correct");
    
    Publish_UICommand(modules, 5, 100);
    TEST_ASSERT_EQ(1, ui.ui_cmd_count, "Publish_UICommand works");
    TEST_ASSERT_EQ_UINT(5, ui.last_cmd, "UI cmd correct");
    
    Publish_ChassisImpact(modules, 50.0f, 45.0f);
    TEST_ASSERT_EQ(1, chassis.impact_count, "Publish_ChassisImpact works");
    TEST_ASSERT_FLOAT_EQ(50.0f, chassis.last_force, 0.1f, "Impact force correct");
    
    TEST_END();
}

static void test_dispatch_performance() {
    TEST_START("Dispatch Performance");
    
    MockMotorModule motor;
    MockUIModule ui;
    MockChassisModule chassis;
    
    auto modules = std::tie(motor, ui, chassis);
    
    DWTCounter::init();
    
    Evt_MotorOffline evt{0x01, 0};
    
    uint32_t start = DWTCounter::get_cycle_count();
    for (int i = 0; i < 100; i++) {
        Publish_Event(evt, modules);
    }
    uint32_t elapsed = DWTCounter::get_cycle_count() - start;
    
    uint32_t avg_cycles = elapsed / 100;
    
    LOG_I("  [INFO] Avg dispatch: %lu cycles", (unsigned long)avg_cycles);
    
#ifdef DEBUG
    TEST_ASSERT(avg_cycles < 200, "Dispatch < 200 cycles (Debug mode)");
#else
    TEST_ASSERT(avg_cycles < 50, "Dispatch < 50 cycles (Release mode)");
#endif
    
    TEST_END();
}

static void test_queue_dispatch() {
    TEST_START("Queue Dispatch");
    
    auto& queue = get_event_queue();
    while (!queue.empty()) {
        EventPacket pkt;
        queue.pop(pkt);
    }
    
    MockMotorModule motor;
    MockUIModule ui;
    
    auto modules = std::tie(motor, ui);
    
    emit_motor_offline(0x01, 0x02);
    emit_ui_command(10, 999);
    
    TEST_ASSERT_EQ_UINT(2, queue.size(), "Queue has 2 events");
    
    Dispatch_Queue_Events(modules);
    
    TEST_ASSERT_EQ(1, motor.motor_offline_count, "Motor event dispatched");
    TEST_ASSERT_EQ(1, ui.ui_cmd_count, "UI event dispatched");
    TEST_ASSERT(queue.empty(), "Queue empty after dispatch");
    
    TEST_END();
}

void run_event_hook_tests() {
    LOG_I("");
    LOG_I("########################################");
    LOG_I("#     EVENT HOOK SYSTEM TESTS          #");
    LOG_I("########################################");
    
    test_sfinae_detection();
    test_single_module_dispatch();
    test_tuple_dispatch();
    test_empty_module_zero_overhead();
    test_publish_helpers();
    test_dispatch_performance();
    test_queue_dispatch();
    
    TestRunner::instance().print_summary();
}

}
}
