#pragma once

#include "EventTypes.hpp"
#include "LockFreeEventQueue.hpp"
#include "DWT.hpp"
#include <type_traits>
#include <tuple>
#include <cstddef>

namespace ER {

namespace detail {

template<typename Module, typename Event, typename = void>
struct has_on_event : std::false_type {};

template<typename Module, typename Event>
struct has_on_event<Module, Event, 
    std::void_t<decltype(std::declval<Module>().on_event(std::declval<const Event&>()))>> 
    : std::true_type {};

template<typename Module, typename Event>
constexpr bool has_on_event_v = has_on_event<Module, Event>::value;

}

template<typename Event, typename Module>
__attribute__((always_inline))
inline void dispatch_single_module(Module& module, const Event& evt) {
    if constexpr (detail::has_on_event_v<Module, Event>) {
        module.on_event(evt);
    }
}

template<typename Event, typename Tuple, std::size_t... I>
__attribute__((always_inline))
inline void publish_event_impl(const Event& evt, Tuple& modules, std::index_sequence<I...>) {
    (dispatch_single_module<Event>(std::get<I>(modules), evt), ...);
}

template<typename Event, typename Tuple>
inline void Publish_Event(const Event& evt, Tuple& modules) {
    publish_event_impl(evt, modules, 
        std::make_index_sequence<std::tuple_size_v<Tuple>>{});
}

template<typename Tuple>
inline void Publish_MotorOffline(Tuple& modules, uint8_t motor_id, uint32_t error_code = 0) {
    Evt_MotorOffline evt{motor_id, error_code};
    Publish_Event(evt, modules);
}

template<typename Tuple>
inline void Publish_UICommand(Tuple& modules, uint8_t cmd, uint32_t val) {
    Evt_UICommand evt{cmd, val};
    Publish_Event(evt, modules);
}

template<typename Tuple>
inline void Publish_ChassisImpact(Tuple& modules, float force, float angle = 0.0f) {
    Evt_ChassisImpact evt{force, angle};
    Publish_Event(evt, modules);
}

template<typename Tuple>
inline void Publish_SensorFault(Tuple& modules, uint8_t sensor_id, uint32_t fault_flags) {
    Evt_SensorFault evt{sensor_id, fault_flags};
    Publish_Event(evt, modules);
}

template<typename Tuple>
inline void Publish_BatteryLow(Tuple& modules, uint8_t percent, float voltage) {
    Evt_BatteryLow evt{percent, voltage};
    Publish_Event(evt, modules);
}

template<typename Tuple>
inline void Publish_Overload(Tuple& modules, uint8_t module_id, float current, float limit) {
    Evt_Overload evt{module_id, current, limit};
    Publish_Event(evt, modules);
}

template<typename Tuple>
inline void Dispatch_Queue_Events(Tuple& modules) {
    EventPacket pkt;
    auto& queue = get_event_queue();
    
    while (queue.pop(pkt)) {
        switch (pkt.type) {
            case EventType::MOTOR_OFFLINE:
                Publish_Event(pkt.payload.motor_offline, modules);
                break;
            case EventType::UI_COMMAND:
                Publish_Event(pkt.payload.ui_cmd, modules);
                break;
            case EventType::CHASSIS_IMPACT:
                Publish_Event(pkt.payload.chassis_impact, modules);
                break;
            case EventType::SENSOR_FAULT:
                Publish_Event(pkt.payload.sensor_fault, modules);
                break;
            case EventType::BATTERY_LOW:
                Publish_Event(pkt.payload.battery_low, modules);
                break;
            case EventType::OVERLOAD:
                Publish_Event(pkt.payload.overload, modules);
                break;
            default:
                break;
        }
    }
}

}
