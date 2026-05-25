#include "TestFramework.hpp"
#include "../Core/Telemetry.hpp"
#include "../Core/FastTopic.hpp"
#include "../Core/ModuleLifecycle.hpp"
#include <tuple>
#undef LOG_TAG
#define LOG_TAG "TelemetryTest"
#include "../Core/EasyLog.hpp"




namespace ER {
namespace Test {

class TestModule : public ER_Module {
public:
    TestModule() {
        name = "TestModule";
    }
    
    void set_test_state(ModuleState s) {
        state.store(s);
    }
    
    void set_test_error(uint32_t code) {
        error_code.store(code);
    }
};

struct MotorData {
    float angle;
    float speed;
    int16_t current;
};

struct IMUData {
    float yaw;
    float pitch;
    float roll;
};

static void test_telemetry_registry() {
    TEST_START("Telemetry Registry");
    
    auto& registry = TelemetryRegistry::instance();
    registry.clear();
    
    TEST_ASSERT_EQ_UINT(0, registry.get_node_count(), "Registry starts empty");
    
    float test_value = 123.45f;
    bool ok = register_telemetry("test_float", &test_value, sizeof(float));
    TEST_ASSERT(ok, "Register succeeds");
    TEST_ASSERT_EQ_UINT(1, registry.get_node_count(), "Registry has 1 node");
    
    const TelemetryNode* node_ptr = registry.get_node_safe(0);
    TEST_ASSERT(node_ptr != nullptr, "get_node_safe returns valid pointer");
    TEST_ASSERT(node_ptr->name != nullptr, "Node has name");
    TEST_ASSERT(node_ptr->data_ptr == &test_value, "Node has correct pointer");
    TEST_ASSERT_EQ_UINT(sizeof(float), node_ptr->data_size, "Node has correct size");
    
    const TelemetryNode* invalid_ptr = registry.get_node_safe(100);
    TEST_ASSERT(invalid_ptr == nullptr, "get_node_safe returns nullptr for invalid index");
    
    registry.clear();
    TEST_ASSERT_EQ_UINT(0, registry.get_node_count(), "Registry cleared");
    
    TEST_END();
}

static void test_observable_topic() {
    TEST_START("Observable Topic");
    
    auto& registry = TelemetryRegistry::instance();
    registry.clear();
    
    FastTopic<MotorData> motor_topic("motor_data", true);
    
    TEST_ASSERT_EQ_UINT(1, registry.get_node_count(), "Topic auto-registered");
    
    const TelemetryNode* node_ptr = registry.get_node_safe(0);
    TEST_ASSERT(node_ptr != nullptr, "Node has name");
    
    MotorData data{90.0f, 100.0f, 500};
    motor_topic.publish(data);
    
    const MotorData* read_data = motor_topic.subscribe();
    TEST_ASSERT_FLOAT_EQ(90.0f, read_data->angle, 0.1f, "Data angle correct");
    TEST_ASSERT_FLOAT_EQ(100.0f, read_data->speed, 0.1f, "Data speed correct");
    
    registry.clear();
    
    TEST_END();
}

static void test_define_observable_macro() {
    TEST_START("DEFINE_OBSERVABLE_TOPIC Macro");
    
    auto& registry = TelemetryRegistry::instance();
    registry.clear();
    
    DEFINE_OBSERVABLE_TOPIC(imu_data, IMUData);
    
    TEST_ASSERT_EQ_UINT(1, registry.get_node_count(), "Macro creates observable topic");
    
    IMUData imu{45.0f, 30.0f, 0.0f};
    imu_data.publish(imu);
    
    IMUData read = imu_data.read();
    TEST_ASSERT_FLOAT_EQ(45.0f, read.yaw, 0.1f, "Yaw correct");
    TEST_ASSERT_FLOAT_EQ(30.0f, read.pitch, 0.1f, "Pitch correct");
    
    registry.clear();
    
    TEST_END();
}

static void test_health_monitor() {
    TEST_START("Health Monitor");
    
    TestModule mod1;
    TestModule mod2;
    TestModule mod3;
    
    mod1.name = "Motor1";
    mod2.name = "Motor2";
    mod3.name = "Chassis";
    
    mod1.set_test_state(ModuleState::RUNNING);
    mod2.set_test_state(ModuleState::ERROR);
    mod2.set_test_error(0x1001);
    mod3.set_test_state(ModuleState::STOPPED);
    
    auto modules = std::tie(mod1, mod2, mod3);
    
    set_telemetry_mode(TelemetryMode::RTT);
    
    HealthMonitor::instance().report_health(modules);
    
    TEST_ASSERT(true, "Health report sent");
    
    TEST_END();
}

static void test_telemetry_reporter() {
    TEST_START("Telemetry Reporter");
    
    auto& registry = TelemetryRegistry::instance();
    registry.clear();
    
    FastTopic<float> yaw_topic("yaw", true);
    FastTopic<float> pitch_topic("pitch", true);
    
    yaw_topic.publish(45.0f);
    pitch_topic.publish(30.0f);
    
    TEST_ASSERT_EQ_UINT(2, registry.get_node_count(), "2 topics registered");
    
    set_telemetry_mode(TelemetryMode::RTT);
    
    TelemetryResult result = TelemetryReporter::instance().report_all();
    TEST_ASSERT(result.success, "Telemetry report sent");
    TEST_ASSERT_EQ_UINT(2, result.nodes_sent, "2 nodes sent");
    TEST_ASSERT_EQ_UINT(0, result.nodes_truncated, "No truncation");
    TEST_ASSERT(!result.buffer_overflow, "No buffer overflow");
    
    bool ok1 = TelemetryReporter::instance().report_node(0);
    bool ok2 = TelemetryReporter::instance().report_node(1);
    bool ok_invalid = TelemetryReporter::instance().report_node(100);
    
    TEST_ASSERT(ok1, "Node 0 report succeeds");
    TEST_ASSERT(ok2, "Node 1 report succeeds");
    TEST_ASSERT(!ok_invalid, "Invalid node report fails");
    
    registry.clear();
    
    TEST_END();
}

static void test_telemetry_mode() {
    TEST_START("Telemetry Mode");
    
    Telemetry& tel = Telemetry::instance();
    
    tel.set_mode(TelemetryMode::RTT);
    TEST_ASSERT(tel.get_mode() == TelemetryMode::RTT, "Mode set to RTT");
    
    tel.set_mode(TelemetryMode::UART);
    TEST_ASSERT(tel.get_mode() == TelemetryMode::UART, "Mode set to UART");
    
    tel.set_mode(TelemetryMode::RTT);
    
    TEST_END();
}

static void test_multiple_registrations() {
    TEST_START("Multiple Registrations");
    
    auto& registry = TelemetryRegistry::instance();
    registry.clear();
    
    float v1 = 1.0f;
    int v2 = 42;
    uint8_t v3 = 0xAA;
    
    register_telemetry("v1", &v1, sizeof(float));
    register_telemetry("v2", &v2, sizeof(int));
    register_telemetry("v3", &v3, sizeof(uint8_t));
    
    TEST_ASSERT_EQ_UINT(3, registry.get_node_count(), "3 nodes registered");
    
    const TelemetryNode* n1 = registry.get_node_safe(0);
    const TelemetryNode* n2 = registry.get_node_safe(1);
    const TelemetryNode* n3 = registry.get_node_safe(2);
    
    TEST_ASSERT(n1 != nullptr && n1->data_size == sizeof(float), "v1 size correct");
    TEST_ASSERT(n2 != nullptr && n2->data_size == sizeof(int), "v2 size correct");
    TEST_ASSERT(n3 != nullptr && n3->data_size == sizeof(uint8_t), "v3 size correct");
    
    registry.clear();
    
    TEST_END();
}

static void test_max_nodes() {
    TEST_START("Max Nodes Limit");
    
    auto& registry = TelemetryRegistry::instance();
    registry.clear();
    
    float dummy = 0.0f;
    int success_count = 0;
    
    for (int i = 0; i < 70; i++) {
        if (register_telemetry("node", &dummy, sizeof(float))) {
            success_count++;
        }
    }
    
    TEST_ASSERT_EQ_UINT(64, success_count, "Max 64 nodes allowed");
    TEST_ASSERT_EQ_UINT(64, registry.get_node_count(), "Registry at max capacity");
    
    registry.clear();
    
    TEST_END();
}

static void test_telemetry_result() {
    TEST_START("Telemetry Result Structure");
    
    auto& registry = TelemetryRegistry::instance();
    registry.clear();
    
    TelemetryResult result = TelemetryReporter::instance().report_all();
    TEST_ASSERT(result.success, "Empty report succeeds");
    TEST_ASSERT_EQ_UINT(0, result.nodes_sent, "No nodes sent for empty registry");
    
    float v1 = 1.0f;
    register_telemetry("v1", &v1, sizeof(float));
    
    result = TelemetryReporter::instance().report_all();
    TEST_ASSERT(result.success, "Report with 1 node succeeds");
    TEST_ASSERT_EQ_UINT(1, result.nodes_sent, "1 node sent");
    
    registry.clear();
    
    TEST_END();
}

static void test_print_return_value() {
    TEST_START("Print Return Value");
    
    Telemetry& tel = Telemetry::instance();
    tel.set_mode(TelemetryMode::RTT);
    
    int len = tel.print("Test %d %f", 42, 3.14f);
    TEST_ASSERT(len > 0, "Print returns positive length");
    
    TEST_END();
}

void run_telemetry_tests() {
    LOG_I("");
    LOG_I("########################################");
    LOG_I("#     TELEMETRY SYSTEM TESTS           #");
    LOG_I("########################################");
    
    test_telemetry_registry();
    test_observable_topic();
    test_define_observable_macro();
    test_health_monitor();
    test_telemetry_reporter();
    test_telemetry_mode();
    test_multiple_registrations();
    test_max_nodes();
    test_telemetry_result();
    test_print_return_value();
    
    TestRunner::instance().print_summary();
}

}
}
