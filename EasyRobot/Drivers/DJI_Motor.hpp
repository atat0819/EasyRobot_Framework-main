#pragma once

#undef LOG_TAG
#define LOG_TAG "DJI_Motor"

#include "MotorDriver.hpp"
#include "../Core/CANBus.hpp"
#include "../Core/EventDispatcher.hpp"
#include "../Core/EasyLog.hpp"
#include "hardware_pool.hpp"
#include <cstdint>
#include <cstring>
#include <cmath>

extern "C" {
#include "FreeRTOS.h"
#include "task.h"
}

namespace ER {

namespace DJI {

struct MotorParameters {
    double reduction_ratio;
    double torque_constant;
    double feedback_current_max;
    double current_max;
    double encoder_resolution;
    
    double encoder_to_deg;
    double rpm_to_radps;
    double encoder_to_rpm;
    double current_to_torque_coefficient;
    double feedback_to_current_coefficient;
    double deg_to_real;
    
    static constexpr double deg_to_rad = 0.017453292519611;
    static constexpr double rad_to_deg = 57.295779513082323;
    static constexpr double PI = 3.14159265358979323846;
    
    MotorParameters(double rr, double tc, double fmc, double mc, double er)
        : reduction_ratio(rr), torque_constant(tc), feedback_current_max(fmc), 
          current_max(mc), encoder_resolution(er)
    {
        encoder_to_deg = 360.0 / encoder_resolution;
        rpm_to_radps = 1.0 / reduction_ratio / 60.0 * 2.0 * PI;
        encoder_to_rpm = 1.0 / reduction_ratio;
        current_to_torque_coefficient = torque_constant / feedback_current_max * current_max;
        feedback_to_current_coefficient = current_max / feedback_current_max;
        deg_to_real = 1.0 / reduction_ratio;
    }
};

struct DJIMotorFeedback {
    uint16_t raw_angle;
    int16_t raw_velocity;
    int16_t raw_current;
    uint8_t temperature;
    uint32_t timestamp;
    
    double angle_deg;
    double angle_rad;
    double velocity_rad;
    double velocity_rpm;
    double current_a;
    double torque_nm;
    double last_angle;
    double total_angle;
};

struct DJIMotorCommand {
    int16_t current;
    int16_t voltage;
};

}

class DJI_MotorBase : public MotorDriver {
public:
    DJI_MotorBase(const char* name, const DJI::MotorParameters& params,
                  const char* bus_name, uint16_t can_id,
                  TopicId topic_fb, TopicId topic_cmd)
        : MotorDriver(name, Frequency::Freq_1000Hz, nullptr, can_id, topic_fb, topic_cmd)
        , params_(params)
        , bus_name_(bus_name)
        , initialized_(false)
        , last_update_time_(0)
        , online_(false)
    {
        memset(&feedback_, 0, sizeof(feedback_));
    }

    DJI_MotorBase(DJI_MotorBase&& other) noexcept
        : MotorDriver(std::move(other))
        , params_(other.params_)
        , bus_name_(other.bus_name_)
        , initialized_(other.initialized_)
        , last_update_time_(other.last_update_time_)
        , online_(other.online_)
        , feedback_(other.feedback_)
    {
        other.initialized_ = false;
        other.bus_name_ = nullptr;
        other.online_ = false;
    }

    DJI_MotorBase& operator=(DJI_MotorBase&& other) noexcept {
        if (this != &other) {
            MotorDriver::operator=(std::move(other));
            params_ = other.params_;
            bus_name_ = other.bus_name_;
            initialized_ = other.initialized_;
            last_update_time_ = other.last_update_time_;
            online_ = other.online_;
            feedback_ = other.feedback_;
            other.initialized_ = false;
            other.bus_name_ = nullptr;
            other.online_ = false;
        }
        return *this;
    }

    bool on_init() override {
        if (!bus_ && bus_name_) {
            bus_ = HardwarePool::get_can_bus(bus_name_);
        }
        
        if (!bus_) {
            set_error(0x01);
            LOG_E("[%s:0x%03X] Error: CAN_Bus '%s' not found", 
                              name, can_id_, bus_name_ ? bus_name_ : "null");
            return false;
        }
        bus_->attach_device(can_id_, this);
        initialized_ = true;
        LOG_I("[%s:0x%03X] Initialized on %s", name, can_id_, bus_name_);
        return true;
    }

    void on_can_rx(uint8_t* data, uint32_t len) override {
        feedback_.raw_angle = (data[0] << 8) | data[1];
        feedback_.raw_velocity = (data[2] << 8) | data[3];
        feedback_.raw_current = (data[4] << 8) | data[5];
        feedback_.temperature = data[6];
        feedback_.timestamp = HAL_GetTick();
        
        update_units();
        update_online_status();
        
        MotorFeedback fb;
        fb.angle = feedback_.angle_deg;
        fb.speed = feedback_.velocity_rpm;
        fb.torque = feedback_.torque_nm;
        fb.temperature = feedback_.temperature;
        fb.timestamp = feedback_.timestamp;
        publish_feedback(fb);
    }
    
    void on_error(uint32_t code) override {
        LOG_E("Error: 0x%08X", code);
        online_ = false;
        apply_command(0);
    }
    
    void on_stop() override {
        online_ = false;
        apply_command(0);
        LOG_I("Motor stopped");
    }
    
    bool on_resume() override {
        online_ = false;
        feedback_.timestamp = 0;
        LOG_I("Motor resumed, waiting for connection...");
        return true;
    }

    constexpr uint32_t get_frequency() const { return 1000; }

    const DJI::DJIMotorFeedback& get_dji_feedback() const { return feedback_; }
    bool is_online() const { return online_; }
    
    double get_angle_deg() const { return feedback_.angle_deg; }
    double get_angle_rad() const { return feedback_.angle_rad; }
    double get_velocity_rad() const { return feedback_.velocity_rad; }
    double get_velocity_rpm() const { return feedback_.velocity_rpm; }
    double get_current() const { return feedback_.current_a; }
    double get_torque() const { return feedback_.torque_nm; }
    double get_total_angle() const { return feedback_.total_angle; }
    uint8_t get_temperature() const { return feedback_.temperature; }

protected:
    void update_units() {
        const auto& p = params_;
        
        double current_angle = feedback_.raw_angle * p.encoder_to_deg;
        
        double last_angle = feedback_.last_angle;
        if (last_angle < 0.1 && last_angle > -0.1) {
            last_angle = current_angle;
        }
        
        if (current_angle - last_angle < -180.0) {
            feedback_.total_angle += (360.0 - last_angle + current_angle) * p.deg_to_real;
        } else if (current_angle - last_angle > 180.0) {
            feedback_.total_angle -= (360.0 - current_angle + last_angle) * p.deg_to_real;
        } else {
            feedback_.total_angle += (current_angle - last_angle) * p.deg_to_real;
        }
        
        feedback_.last_angle = current_angle;
        feedback_.angle_deg = current_angle;
        feedback_.angle_rad = current_angle * p.deg_to_rad;
        feedback_.velocity_rpm = feedback_.raw_velocity * p.encoder_to_rpm;
        feedback_.velocity_rad = feedback_.raw_velocity * p.rpm_to_radps;
        feedback_.current_a = feedback_.raw_current * p.feedback_to_current_coefficient;
        feedback_.torque_nm = feedback_.raw_current * p.current_to_torque_coefficient;
    }

    void update_online_status() {
        uint32_t now = HAL_GetTick();
        uint32_t elapsed = now - last_update_time_;
        last_update_time_ = now;
        
        online_ = (elapsed < 100);
    }

    void apply_command(int16_t current) override {
        if (!bus_) return;
        
        if (can_id_ >= 0x201 && can_id_ <= 0x204) {
            uint8_t motor_idx = (can_id_ - 0x201) * 2;
            bus_->aggregate_set(0x200, motor_idx, current);
        } else if (can_id_ >= 0x205 && can_id_ <= 0x208) {
            uint8_t motor_idx = (can_id_ - 0x205) * 2;
            bus_->aggregate_set(0x1FF, motor_idx, current);
        }
    }

    void safe_shutdown() override {
        apply_command(0);
    }

protected:
    DJI::MotorParameters params_;
    const char* bus_name_;
    bool initialized_;
    uint32_t last_update_time_;
    bool online_;
    DJI::DJIMotorFeedback feedback_;
};

class DJI_M3508 : public DJI_MotorBase {
public:
    DJI_M3508()
        : DJI_MotorBase("M3508", 
            DJI::MotorParameters(268.0 / 17.0, 0.3, 16384, 20, 8192),
            nullptr, 0, static_cast<TopicId>(0), static_cast<TopicId>(0))
    {}

    DJI_M3508(const char* bus_name, uint16_t can_id,
              TopicId topic_fb, TopicId topic_cmd)
        : DJI_MotorBase("M3508", 
            DJI::MotorParameters(268.0 / 17.0, 0.3, 16384, 20, 8192),
            bus_name, can_id, topic_fb, topic_cmd)
    {}
};

class DJI_GM6020 : public DJI_MotorBase {
public:
    DJI_GM6020()
        : DJI_MotorBase("GM6020", 
            DJI::MotorParameters(1.0, 0.7, 16384, 3, 8192),
            nullptr, 0, static_cast<TopicId>(0), static_cast<TopicId>(0))
    {}

    DJI_GM6020(const char* bus_name, uint16_t can_id,
               TopicId topic_fb, TopicId topic_cmd)
        : DJI_MotorBase("GM6020", 
            DJI::MotorParameters(1.0, 0.7, 16384, 3, 8192),
            bus_name, can_id, topic_fb, topic_cmd)
    {}

protected:
    void apply_command(int16_t voltage) override {
        if (!bus_) return;
        
        if (can_id_ >= 0x205 && can_id_ <= 0x208) {
            uint8_t motor_idx = (can_id_ - 0x205) * 2;
            bus_->aggregate_set(0x1FF, motor_idx, voltage);
        } else if (can_id_ >= 0x209 && can_id_ <= 0x20B) {
            uint8_t motor_idx = (can_id_ - 0x209) * 2;
            bus_->aggregate_set(0x2FF, motor_idx, voltage);
        }
    }
};

class DJI_M2006 : public DJI_MotorBase {
public:
    DJI_M2006()
        : DJI_MotorBase("M2006", 
            DJI::MotorParameters(36.0, 0.18 / 36.0, 16384, 10, 8192),
            nullptr, 0, static_cast<TopicId>(0), static_cast<TopicId>(0))
    {}

    DJI_M2006(const char* bus_name, uint16_t can_id,
              TopicId topic_fb, TopicId topic_cmd)
        : DJI_MotorBase("M2006", 
            DJI::MotorParameters(36.0, 0.18 / 36.0, 16384, 10, 8192),
            bus_name, can_id, topic_fb, topic_cmd)
    {}
};

using DJI_M3508_Old = DJI_M3508;

}
