#pragma once

#undef LOG_TAG
#define LOG_TAG "GM6020"

#include "MotorDriver.hpp"
#include "../Core/CANBus.hpp"
#include "../Core/EventDispatcher.hpp"
#include "../Core/EasyLog.hpp"
#include "hardware_pool.hpp"
#include <cstdint>
#include <cstring>

extern "C" {
#include "FreeRTOS.h"
#include "task.h"
}

namespace ER {

class DJI_GM6020 : public MotorDriver {
public:
    DJI_GM6020()
        : MotorDriver("GM6020", Frequency::Freq_500Hz, nullptr, 0,
                       static_cast<TopicId>(0), static_cast<TopicId>(0))
        , initialized_(false)
        , bus_name_(nullptr)
    {}

    DJI_GM6020(const char* bus_name, uint16_t can_id,
               TopicId topic_fb, TopicId topic_cmd)
        : MotorDriver("GM6020", Frequency::Freq_500Hz, nullptr, can_id,
                       topic_fb, topic_cmd)
        , initialized_(false)
        , bus_name_(bus_name)
    {}

    DJI_GM6020(DJI_GM6020&& other) noexcept
        : MotorDriver(std::move(other))
        , initialized_(other.initialized_)
        , bus_name_(other.bus_name_)
    {
        other.initialized_ = false;
        other.bus_name_ = nullptr;
    }

    DJI_GM6020& operator=(DJI_GM6020&& other) noexcept {
        if (this != &other) {
            MotorDriver::operator=(std::move(other));
            initialized_ = other.initialized_;
            bus_name_ = other.bus_name_;
            other.initialized_ = false;
            other.bus_name_ = nullptr;
        }
        return *this;
    }

    bool on_init() override {
        if (!bus_ && bus_name_) {
            bus_ = HardwarePool::get_can_bus(bus_name_);
        }
        
        if (!bus_) {
            set_error(0x01);
            LOG_E("[GM6020:0x%03X] Error: CAN_Bus '%s' not found", 
                can_id_, bus_name_ ? bus_name_ : "null");
            return false;
        }
        
        bus_->attach_device(can_id_, this);
        initialized_ = true;
        LOG_I("[GM6020:0x%03X] Initialized on %s", can_id_, bus_name_);
        return true;
    }

    void on_can_rx(uint8_t* data, uint32_t len) override {
        MotorFeedback fb;
        fb.angle = (data[0] << 8) | data[1];
        fb.speed = (data[2] << 8) | data[3];
        fb.torque = (data[4] << 8) | data[5];
        fb.temperature = data[6];
        fb.timestamp = HAL_GetTick();
        publish_feedback(fb);
    }

    constexpr uint32_t get_frequency() const { return 500; }

protected:
    void apply_command(int16_t voltage) override {
        if (!bus_) return;
        if (can_id_ >= 0x205 && can_id_ <= 0x208) {
            uint8_t motor_idx = (can_id_ - 0x205) * 2;
            bus_->aggregate_set(0x1FF, motor_idx, voltage);
        } else if (can_id_ >= 0x201 && can_id_ <= 0x204) {
            uint8_t motor_idx = (can_id_ - 0x201) * 2;
            bus_->aggregate_set(0x2FF, motor_idx, voltage);
        }
    }

    void safe_shutdown() override {
        apply_command(0);
    }

private:
    bool initialized_;
    const char* bus_name_;
};

}
