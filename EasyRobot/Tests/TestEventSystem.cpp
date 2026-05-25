#include "TestFramework.hpp"
#include "../Core/EventTypes.hpp"
#include "../Core/LockFreeEventQueue.hpp"
#include "../Core/EventDispatcher.hpp"
#include "../Core/DWT.hpp"
#undef LOG_TAG
#define LOG_TAG "EventTest"
#include "../Core/EasyLog.hpp"




namespace ER {
namespace Test {

static void test_event_packet_size() {
    TEST_START("Event Packet Size");
    
    TEST_ASSERT(sizeof(EventPacket) <= 32, "EventPacket size <= 32 bytes");
    TEST_ASSERT(sizeof(EventType) == 1, "EventType size is 1 byte");
    TEST_ASSERT(alignof(EventPacket) >= 4, "EventPacket alignment >= 4");
    
    TEST_END();
}

static void test_queue_initial_state() {
    TEST_START("Queue Initial State");
    
    LockFreeEventQueue<16> queue;
    
    TEST_ASSERT(queue.empty(), "New queue is empty");
    TEST_ASSERT_EQ_UINT(0, queue.size(), "New queue size is 0");
    TEST_ASSERT_EQ_UINT(15, queue.capacity(), "Queue capacity is N-1");
    
    TEST_END();
}

static void test_single_push_pop() {
    TEST_START("Single Push/Pop");
    
    LockFreeEventQueue<16> queue;
    
    EventPacket in_pkt;
    in_pkt.type = EventType::MOTOR_OFFLINE;
    in_pkt.payload.motor_offline.motor_id = 0x01;
    in_pkt.payload.motor_offline.error_code = 0xDEAD;
    
    bool push_ok = queue.push(in_pkt);
    TEST_ASSERT(push_ok, "Push succeeds");
    TEST_ASSERT_FALSE(queue.empty(), "Queue not empty after push");
    TEST_ASSERT_EQ_UINT(1, queue.size(), "Queue size is 1");
    
    EventPacket out_pkt;
    bool pop_ok = queue.pop(out_pkt);
    TEST_ASSERT(pop_ok, "Pop succeeds");
    TEST_ASSERT_EQ(static_cast<int>(EventType::MOTOR_OFFLINE), 
                   static_cast<int>(out_pkt.type), "Event type matches");
    TEST_ASSERT_EQ_UINT(0x01, out_pkt.payload.motor_offline.motor_id, "Motor ID matches");
    TEST_ASSERT_EQ_UINT(0xDEAD, out_pkt.payload.motor_offline.error_code, "Error code matches");
    
    TEST_ASSERT(queue.empty(), "Queue empty after pop");
    
    TEST_END();
}

static void test_fifo_order() {
    TEST_START("FIFO Order");
    
    LockFreeEventQueue<16> queue;
    
    for (uint8_t i = 0; i < 5; i++) {
        EventPacket pkt;
        pkt.type = EventType::UI_COMMAND;
        pkt.payload.ui_cmd.cmd = i;
        pkt.payload.ui_cmd.val = i * 100;
        queue.push(pkt);
    }
    
    TEST_ASSERT_EQ_UINT(5, queue.size(), "Queue has 5 events");
    
    for (uint8_t i = 0; i < 5; i++) {
        EventPacket pkt;
        queue.pop(pkt);
        TEST_ASSERT_EQ_UINT(i, pkt.payload.ui_cmd.cmd, "FIFO order preserved");
    }
    
    TEST_END();
}

static void test_queue_full() {
    TEST_START("Queue Full");
    
    LockFreeEventQueue<8> queue;
    
    for (int i = 0; i < 10; i++) {
        EventPacket pkt;
        pkt.type = EventType::MOTOR_OFFLINE;
        bool ok = queue.push(pkt);
        if (i < 7) {
            TEST_ASSERT(ok, "Push succeeds before full");
        } else {
            TEST_ASSERT_FALSE(ok, "Push fails when full");
        }
    }
    
    TEST_ASSERT_EQ_UINT(7, queue.size(), "Queue size at capacity");
    
    TEST_END();
}

static void test_isr_push() {
    TEST_START("ISR Push");
    
    LockFreeEventQueue<16> queue;
    
    EventPacket pkt;
    pkt.type = EventType::SENSOR_FAULT;
    pkt.payload.sensor_fault.sensor_id = 0x10;
    pkt.payload.sensor_fault.fault_flags = 0xFF;
    
    bool ok = queue.push_from_isr(pkt);
    TEST_ASSERT(ok, "ISR push succeeds");
    
    EventPacket out;
    ok = queue.pop(out);
    TEST_ASSERT(ok, "Pop after ISR push succeeds");
    TEST_ASSERT_EQ(static_cast<int>(EventType::SENSOR_FAULT), 
                   static_cast<int>(out.type), "ISR event type correct");
    
    TEST_END();
}

static void test_event_types() {
    TEST_START("Event Types");
    
    EventPacket pkt;
    
    pkt.type = EventType::MOTOR_OFFLINE;
    TEST_ASSERT_EQ(static_cast<int>(EventType::MOTOR_OFFLINE), 
                   static_cast<int>(pkt.type), "MOTOR_OFFLINE type");
    
    pkt.type = EventType::UI_COMMAND;
    TEST_ASSERT_EQ(static_cast<int>(EventType::UI_COMMAND), 
                   static_cast<int>(pkt.type), "UI_COMMAND type");
    
    pkt.type = EventType::CHASSIS_IMPACT;
    TEST_ASSERT_EQ(static_cast<int>(EventType::CHASSIS_IMPACT), 
                   static_cast<int>(pkt.type), "CHASSIS_IMPACT type");
    
    pkt.type = EventType::SENSOR_FAULT;
    TEST_ASSERT_EQ(static_cast<int>(EventType::SENSOR_FAULT), 
                   static_cast<int>(pkt.type), "SENSOR_FAULT type");
    
    pkt.type = EventType::BATTERY_LOW;
    TEST_ASSERT_EQ(static_cast<int>(EventType::BATTERY_LOW), 
                   static_cast<int>(pkt.type), "BATTERY_LOW type");
    
    pkt.type = EventType::OVERLOAD;
    TEST_ASSERT_EQ(static_cast<int>(EventType::OVERLOAD), 
                   static_cast<int>(pkt.type), "OVERLOAD type");
    
    TEST_END();
}

static void test_event_string_conversion() {
    TEST_START("Event String Conversion");
    
    TEST_ASSERT(event_type_to_string(EventType::NONE) != nullptr, "NONE has string");
    TEST_ASSERT(event_type_to_string(EventType::MOTOR_OFFLINE) != nullptr, "MOTOR_OFFLINE has string");
    TEST_ASSERT(event_type_to_string(EventType::UI_COMMAND) != nullptr, "UI_COMMAND has string");
    TEST_ASSERT(event_type_to_string(EventType::CHASSIS_IMPACT) != nullptr, "CHASSIS_IMPACT has string");
    
    TEST_END();
}

static void test_push_performance() {
    TEST_START("Push Performance");
    
    LockFreeEventQueue<64> queue;
    DWTCounter::init();
    
    EventPacket pkt;
    pkt.type = EventType::MOTOR_OFFLINE;
    
    uint32_t start = DWTCounter::get_cycle_count();
    for (int i = 0; i < 50; i++) {
        queue.push(pkt);
    }
    uint32_t elapsed = DWTCounter::get_cycle_count() - start;
    
    uint32_t avg_cycles = elapsed / 50;
    
    LOG_I("  [INFO] Avg push: %lu cycles", (unsigned long)avg_cycles);
    
#ifdef DEBUG
    TEST_ASSERT(avg_cycles < 500, "Push < 500 cycles (Debug mode, Release ~20)");
#else
    TEST_ASSERT(avg_cycles < 100, "Push < 100 cycles (Release mode)");
#endif
    
    TEST_END();
}

static void test_pop_performance() {
    TEST_START("Pop Performance");
    
    LockFreeEventQueue<64> queue;
    DWTCounter::init();
    
    EventPacket pkt;
    pkt.type = EventType::MOTOR_OFFLINE;
    
    for (int i = 0; i < 50; i++) {
        queue.push(pkt);
    }
    
    uint32_t start = DWTCounter::get_cycle_count();
    for (int i = 0; i < 50; i++) {
        queue.pop(pkt);
    }
    uint32_t elapsed = DWTCounter::get_cycle_count() - start;
    
    uint32_t avg_cycles = elapsed / 50;
    
    LOG_I("  [INFO] Avg pop: %lu cycles", (unsigned long)avg_cycles);
    
#ifdef DEBUG
    TEST_ASSERT(avg_cycles < 500, "Pop < 500 cycles (Debug mode, Release ~20)");
#else
    TEST_ASSERT(avg_cycles < 100, "Pop < 100 cycles (Release mode)");
#endif
    
    TEST_END();
}

static void test_global_queue() {
    TEST_START("Global Queue");
    
    auto& queue = get_event_queue();
    
    while (!queue.empty()) {
        EventPacket pkt;
        queue.pop(pkt);
    }
    
    TEST_ASSERT(queue.empty(), "Global queue starts empty");
    TEST_ASSERT_EQ_UINT(63, queue.capacity(), "Global queue capacity is 63");
    
    EventPacket pkt;
    pkt.type = EventType::MOTOR_OFFLINE;
    bool ok = queue.push(pkt);
    TEST_ASSERT(ok, "Push to global queue succeeds");
    TEST_ASSERT_EQ_UINT(1, queue.size(), "Global queue size is 1");
    
    queue.pop(pkt);
    TEST_ASSERT(queue.empty(), "Global queue empty after pop");
    
    TEST_END();
}

static void test_emit_functions() {
    TEST_START("Emit Functions");
    
    auto& queue = get_event_queue();
    while (!queue.empty()) {
        EventPacket pkt;
        queue.pop(pkt);
    }
    
    emit_motor_offline(0x01, 0x02);
    TEST_ASSERT_EQ_UINT(1, queue.size(), "emit_motor_offline adds event");
    
    emit_ui_command(1, 100);
    TEST_ASSERT_EQ_UINT(2, queue.size(), "emit_ui_command adds event");
    
    emit_chassis_impact(50.0f, 45.0f);
    TEST_ASSERT_EQ_UINT(3, queue.size(), "emit_chassis_impact adds event");
    
    emit_sensor_fault(0x10, 0xFF);
    TEST_ASSERT_EQ_UINT(4, queue.size(), "emit_sensor_fault adds event");
    
    emit_battery_low(15, 10.5f);
    TEST_ASSERT_EQ_UINT(5, queue.size(), "emit_battery_low adds event");
    
    emit_overload(0x01, 20.0f, 15.0f);
    TEST_ASSERT_EQ_UINT(6, queue.size(), "emit_overload adds event");
    
    while (!queue.empty()) {
        EventPacket pkt;
        queue.pop(pkt);
    }
    
    TEST_END();
}

static void test_dispatcher() {
    TEST_START("Event Dispatcher");
    
    auto& queue = get_event_queue();
    while (!queue.empty()) {
        EventPacket pkt;
        queue.pop(pkt);
    }
    
    emit_motor_offline(0x01, 0x02);
    emit_ui_command(1, 100);
    
    TEST_ASSERT_EQ_UINT(2, queue.size(), "Queue has 2 events");
    
    EventDispatcher::instance().dispatch_all();
    
    TEST_ASSERT(queue.empty(), "Queue empty after dispatch_all");
    
    TEST_END();
}

void run_event_tests() {
    LOG_I("");
    LOG_I("########################################");
    LOG_I("#     EVENT SYSTEM UNIT TESTS          #");
    LOG_I("########################################");
    
    test_event_packet_size();
    test_queue_initial_state();
    test_single_push_pop();
    test_fifo_order();
    test_queue_full();
    test_isr_push();
    test_event_types();
    test_event_string_conversion();
    test_push_performance();
    test_pop_performance();
    test_global_queue();
    test_emit_functions();
    test_dispatcher();
    
    TestRunner::instance().print_summary();
}

}
}
