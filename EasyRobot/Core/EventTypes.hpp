#pragma once

#include <cstdint>

namespace ER {

struct Evt_MotorOffline {
    uint8_t motor_id;
    uint32_t error_code;
};

struct Evt_UICommand {
    uint8_t cmd;
    uint32_t val;
};

struct Evt_ChassisImpact {
    float impact_force;
    float impact_angle;
};

struct Evt_SensorFault {
    uint8_t sensor_id;
    uint32_t fault_flags;
};

struct Evt_BatteryLow {
    uint8_t battery_percent;
    float voltage;
};

struct Evt_Overload {
    uint8_t module_id;
    float current_value;
    float limit_value;
};

enum class EventType : uint8_t {
    NONE = 0,
    MOTOR_OFFLINE,
    UI_COMMAND,
    CHASSIS_IMPACT,
    SENSOR_FAULT,
    BATTERY_LOW,
    OVERLOAD
};

constexpr const char* event_type_to_string(EventType type) {
    switch (type) {
        case EventType::NONE:           return "NONE";
        case EventType::MOTOR_OFFLINE:  return "MOTOR_OFFLINE";
        case EventType::UI_COMMAND:     return "UI_COMMAND";
        case EventType::CHASSIS_IMPACT: return "CHASSIS_IMPACT";
        case EventType::SENSOR_FAULT:   return "SENSOR_FAULT";
        case EventType::BATTERY_LOW:    return "BATTERY_LOW";
        case EventType::OVERLOAD:       return "OVERLOAD";
        default:                        return "UNKNOWN";
    }
}

struct EventPacket {
    EventType type = EventType::NONE;
    uint32_t timestamp = 0;
    union {
        Evt_MotorOffline  motor_offline;
        Evt_UICommand     ui_cmd;
        Evt_ChassisImpact chassis_impact;
        Evt_SensorFault   sensor_fault;
        Evt_BatteryLow    battery_low;
        Evt_Overload      overload;
    } payload;
    
    EventPacket() : type(EventType::NONE), timestamp(0) {}
};

}
