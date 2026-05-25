#pragma once

#undef LOG_TAG
#define LOG_TAG "Event"

#include "EventTypes.hpp"
#include "LockFreeEventQueue.hpp"
#include "DWT.hpp"
#include "Types.hpp"
#include "FrameworkConfig.hpp"
#include "EasyLog.hpp"
#include <functional>
#include <type_traits>

extern "C" {
#include "stm32f4xx_hal.h"
}

namespace ER {

namespace detail {

template<typename T, typename = void>
struct has_on_motor_offline : std::false_type {};

template<typename T>
struct has_on_motor_offline<T, std::void_t<decltype(std::declval<T>().on_motor_offline(std::declval<const Evt_MotorOffline&>()))>> 
    : std::is_same<decltype(std::declval<T>().on_motor_offline(std::declval<const Evt_MotorOffline&>())), void> {};

template<typename T, typename = void>
struct has_on_ui_command : std::false_type {};

template<typename T>
struct has_on_ui_command<T, std::void_t<decltype(std::declval<T>().on_ui_command(std::declval<const Evt_UICommand&>()))>> 
    : std::is_same<decltype(std::declval<T>().on_ui_command(std::declval<const Evt_UICommand&>())), void> {};

template<typename T, typename = void>
struct has_on_chassis_impact : std::false_type {};

template<typename T>
struct has_on_chassis_impact<T, std::void_t<decltype(std::declval<T>().on_chassis_impact(std::declval<const Evt_ChassisImpact&>()))>> 
    : std::is_same<decltype(std::declval<T>().on_chassis_impact(std::declval<const Evt_ChassisImpact&>())), void> {};

template<typename T, typename = void>
struct has_on_sensor_fault : std::false_type {};

template<typename T>
struct has_on_sensor_fault<T, std::void_t<decltype(std::declval<T>().on_sensor_fault(std::declval<const Evt_SensorFault&>()))>> 
    : std::is_same<decltype(std::declval<T>().on_sensor_fault(std::declval<const Evt_SensorFault&>())), void> {};

template<typename T, typename = void>
struct has_on_battery_low : std::false_type {};

template<typename T>
struct has_on_battery_low<T, std::void_t<decltype(std::declval<T>().on_battery_low(std::declval<const Evt_BatteryLow&>()))>> 
    : std::is_same<decltype(std::declval<T>().on_battery_low(std::declval<const Evt_BatteryLow&>())), void> {};

template<typename T, typename = void>
struct has_on_overload : std::false_type {};

template<typename T>
struct has_on_overload<T, std::void_t<decltype(std::declval<T>().on_overload(std::declval<const Evt_Overload&>()))>> 
    : std::is_same<decltype(std::declval<T>().on_overload(std::declval<const Evt_Overload&>())), void> {};

template<typename T>
constexpr bool has_on_motor_offline_v = has_on_motor_offline<T>::value;

template<typename T>
constexpr bool has_on_ui_command_v = has_on_ui_command<T>::value;

template<typename T>
constexpr bool has_on_chassis_impact_v = has_on_chassis_impact<T>::value;

template<typename T>
constexpr bool has_on_sensor_fault_v = has_on_sensor_fault<T>::value;

template<typename T>
constexpr bool has_on_battery_low_v = has_on_battery_low<T>::value;

template<typename T>
constexpr bool has_on_overload_v = has_on_overload<T>::value;

}

template<typename T>
void dispatch_event_to_module(T& module, const EventPacket& pkt) {
    switch (pkt.type) {
        case EventType::MOTOR_OFFLINE:
            if constexpr (detail::has_on_motor_offline_v<T>) {
                module.on_motor_offline(pkt.payload.motor_offline);
            }
            break;
            
        case EventType::UI_COMMAND:
            if constexpr (detail::has_on_ui_command_v<T>) {
                module.on_ui_command(pkt.payload.ui_cmd);
            }
            break;
            
        case EventType::CHASSIS_IMPACT:
            if constexpr (detail::has_on_chassis_impact_v<T>) {
                module.on_chassis_impact(pkt.payload.chassis_impact);
            }
            break;
            
        case EventType::SENSOR_FAULT:
            if constexpr (detail::has_on_sensor_fault_v<T>) {
                module.on_sensor_fault(pkt.payload.sensor_fault);
            }
            break;
            
        case EventType::BATTERY_LOW:
            if constexpr (detail::has_on_battery_low_v<T>) {
                module.on_battery_low(pkt.payload.battery_low);
            }
            break;
            
        case EventType::OVERLOAD:
            if constexpr (detail::has_on_overload_v<T>) {
                module.on_overload(pkt.payload.overload);
            }
            break;
            
        default:
            break;
    }
}

class EventDispatcher {
public:
    using EventHandler = void(*)(const EventPacket&);

    static EventDispatcher& instance() {
        static EventDispatcher inst;
        return inst;
    }

    void register_handler(EventHandler handler) {
        ISRSafeCriticalSection critical;
        for (size_t i = 0; i < MAX_HANDLERS; ++i) {
            if (!handlers_[i]) {
                handlers_[i] = handler;
                handler_count_.fetch_add(1, std::memory_order_relaxed);
                return;
            }
        }
    }

    void set_debug_output(bool enable) {
        debug_output_.store(enable, std::memory_order_relaxed);
    }

    void dispatch_all() {
        EventPacket pkt;
        while (get_event_queue().pop(pkt)) {
            dispatch_packet(pkt);
        }
    }

    void dispatch_one() {
        EventPacket pkt;
        if (get_event_queue().pop(pkt)) {
            dispatch_packet(pkt);
        }
    }

    size_t pending_count() const {
        return get_event_queue().size();
    }

private:
    EventDispatcher() : handler_count_(0), debug_output_(true) {
        for (size_t i = 0; i < MAX_HANDLERS; ++i) {
            handlers_[i] = nullptr;
        }
    }

    void dispatch_packet(const EventPacket& pkt) {
        if (debug_output_.load(std::memory_order_relaxed)) {
            LOG_D("%s (ts=%u)", 
                              event_type_to_string(pkt.type), pkt.timestamp);
        }
        
        ISRSafeCriticalSection critical;
        size_t count = handler_count_.load(std::memory_order_acquire);
        for (size_t i = 0; i < count; ++i) {
            if (handlers_[i]) {
                handlers_[i](pkt);
            }
        }
    }

    static constexpr size_t MAX_HANDLERS = ER_EVENT_MAX_HANDLERS;
    EventHandler handlers_[MAX_HANDLERS];
    std::atomic<size_t> handler_count_;
    std::atomic<bool> debug_output_;
};

inline void emit_event(const EventPacket& pkt) {
    EventPacket timed_pkt = pkt;
    timed_pkt.timestamp = DWTCounter::get_us();
    
    if (!get_event_queue().push(timed_pkt)) {
        LOG_E("Event queue full, event dropped!");
    }
}

inline void emit_motor_offline(uint8_t motor_id, uint32_t error_code = 0) {
    EventPacket pkt;
    pkt.type = EventType::MOTOR_OFFLINE;
    pkt.payload.motor_offline.motor_id = motor_id;
    pkt.payload.motor_offline.error_code = error_code;
    emit_event(pkt);
}

inline void emit_ui_command(uint8_t cmd, uint32_t val) {
    EventPacket pkt;
    pkt.type = EventType::UI_COMMAND;
    pkt.payload.ui_cmd.cmd = cmd;
    pkt.payload.ui_cmd.val = val;
    emit_event(pkt);
}

inline void emit_chassis_impact(float force, float angle = 0.0f) {
    EventPacket pkt;
    pkt.type = EventType::CHASSIS_IMPACT;
    pkt.payload.chassis_impact.impact_force = force;
    pkt.payload.chassis_impact.impact_angle = angle;
    emit_event(pkt);
}

inline void emit_sensor_fault(uint8_t sensor_id, uint32_t fault_flags) {
    EventPacket pkt;
    pkt.type = EventType::SENSOR_FAULT;
    pkt.payload.sensor_fault.sensor_id = sensor_id;
    pkt.payload.sensor_fault.fault_flags = fault_flags;
    emit_event(pkt);
}

inline void emit_battery_low(uint8_t percent, float voltage) {
    EventPacket pkt;
    pkt.type = EventType::BATTERY_LOW;
    pkt.payload.battery_low.battery_percent = percent;
    pkt.payload.battery_low.voltage = voltage;
    emit_event(pkt);
}

inline void emit_overload(uint8_t module_id, float current, float limit) {
    EventPacket pkt;
    pkt.type = EventType::OVERLOAD;
    pkt.payload.overload.module_id = module_id;
    pkt.payload.overload.current_value = current;
    pkt.payload.overload.limit_value = limit;
    emit_event(pkt);
}

}
