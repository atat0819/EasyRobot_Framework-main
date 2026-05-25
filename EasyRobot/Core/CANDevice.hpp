#pragma once

#include <cstdint>

namespace ER {

class CAN_Bus;

class CAN_Device {
public:
    CAN_Device(CAN_Bus* bus, uint32_t can_id)
        : bus_(bus), can_id_(can_id) {}
    
    virtual ~CAN_Device() = default;
    
    virtual void on_can_rx(uint8_t* data, uint32_t len) = 0;
    
    CAN_Bus* get_bus() const { return bus_; }
    uint32_t get_can_id() const { return can_id_; }

protected:
    CAN_Bus* bus_;
    uint32_t can_id_;
};

}
