#pragma once

#undef LOG_TAG
#define LOG_TAG "DM_Test"

#include "../Core/BaseModule.hpp"
#include "../Core/CANBus.hpp"
#include "../Core/EasyLog.hpp"
#include "../Algorithms/PIDController.hpp"
#include <cmath>
#include <cstring>

extern "C" {
#include "can.h"
}

namespace ER {
namespace Modules {

struct DMMotorFeedback {
    uint8_t motor_id;
    uint8_t error_code;
    float angle_rad;
    float angle_deg;
    float velocity_rad;
    float torque_nm;
    uint32_t timestamp;
};

class DM_Motor_Test : public BaseModule, public CAN_Device {
public:
    DM_Motor_Test(const char* name, CAN_Bus* bus, uint16_t feedback_id, uint16_t send_id,
                  uint32_t frequency = 1000)
        : BaseModule(name, HzToFreq(frequency)),
          CAN_Device(bus, feedback_id),
          hcan_(bus ? bus->get_handle() : nullptr),
          feedback_id_(feedback_id),
          send_id_(send_id),
          last_rx_time_(0),
          rx_count_(0),
          enable_step_(0),
          is_enabled_(false) {
        
        p_min_ = -3.141592653589793f;
        p_max_ = 3.141592653589793f;
        v_min_ = -30.0f;
        v_max_ = 30.0f;
        t_min_ = -2.0f;
        t_max_ = 2.0f;
        kp_min_ = 0.0f;
        kp_max_ = 500.0f;
        kd_min_ = 0.0f;
        kd_max_ = 5.0f;
    }

    bool on_init() override {
        if (!bus_) {
            LOG_E("Error: CAN_Bus is null");
            return false;
        }
        
        bus_->attach_device(feedback_id_, this);
        
        LOG_I("DM Motor Test initialized");
        LOG_I("  Feedback ID: 0x%03X", feedback_id_);
        LOG_I("  Send ID: 0x%03X", send_id_);
        return true;
    }

    void on_update() override {
        uint32_t now = HAL_GetTick();
        
        static uint32_t last_print_time = 0;
        if (now - last_print_time > 1000) {
            LOG_D("RX count: %u, Last RX: %u ms ago", name, rx_count_, now - last_rx_time_);
            last_print_time = now;
        }
        
        if (last_rx_time_ != 0 && (now - last_rx_time_) > 100) {
        }
    }

    void on_can_rx(uint8_t* data, uint32_t len) override {
        if (len < 6) {
            return;
        }
        
        parseFeedback(data);
        last_rx_time_ = HAL_GetTick();
        rx_count_++;
    }

    void parseFeedback(const uint8_t* data) {
        feedback_.motor_id = data[0] & 0x0F;
        feedback_.error_code = (data[0] >> 4) & 0x0F;
        
        uint16_t angle_raw = (data[1] << 8) | data[2];
        uint16_t vel_raw = (data[3] << 4) | (data[4] >> 4);
        uint16_t tor_raw = ((data[4] & 0x0F) << 8) | data[5];
        
        feedback_.angle_rad = uintToFloat(angle_raw, p_min_, p_max_, 16);
        feedback_.angle_deg = feedback_.angle_rad * 57.295779513082323f;
        feedback_.velocity_rad = uintToFloat(vel_raw, v_min_, v_max_, 12);
        feedback_.torque_nm = uintToFloat(tor_raw, t_min_, t_max_, 12);
        feedback_.timestamp = HAL_GetTick();
    }

    void sendZeroControl() {
        ctrlMit(0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    }

    void ctrlMit(float pos, float vel, float kp, float kd, float torque) {
        if (!hcan_) return;
        
        uint16_t pos_tmp = floatToUint(pos, p_min_, p_max_, 16);
        uint16_t vel_tmp = floatToUint(vel, v_min_, v_max_, 12);
        uint16_t kp_tmp = floatToUint(kp, kp_min_, kp_max_, 12);
        uint16_t kd_tmp = floatToUint(kd, kd_min_, kd_max_, 12);
        uint16_t tor_tmp = floatToUint(torque, t_min_, t_max_, 12);
        
        uint8_t tx_data[8];
        tx_data[0] = (pos_tmp >> 8);
        tx_data[1] = pos_tmp & 0xFF;
        tx_data[2] = (vel_tmp >> 4);
        tx_data[3] = ((vel_tmp & 0x0F) << 4) | (kp_tmp >> 8);
        tx_data[4] = kp_tmp & 0xFF;
        tx_data[5] = (kd_tmp >> 4);
        tx_data[6] = ((kd_tmp & 0x0F) << 4) | (tor_tmp >> 8);
        tx_data[7] = tor_tmp & 0xFF;
        
        sendCANFrame(send_id_, tx_data);
    }

    void enable() {
        if (!hcan_) return;
        uint8_t tx_data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
        sendCANFrame(send_id_, tx_data);
        LOG_D("Enable command sent");
    }

    void disable() {
        if (!hcan_) return;
        uint8_t tx_data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
        sendCANFrame(send_id_, tx_data);
        LOG_D("Disable command sent");
    }

    void clearError() {
        if (!hcan_) return;
        uint8_t tx_data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB};
        sendCANFrame(send_id_, tx_data);
        LOG_D("Clear error command sent (0xFB)");
    }

    const DMMotorFeedback& getFeedback() const { return feedback_; }
    uint32_t getRxCount() const { return rx_count_; }
    bool isEnabled() const { return is_enabled_; }
    
    void setIsEnabled(bool enabled) {
        is_enabled_ = enabled;
    }
    
    void setAnglePID(float kp, float ki, float kd, float out_max, float int_max) {
        PIDController::Config config;
        config.kp = kp;
        config.ki = ki;
        config.kd = kd;
        config.output_max = out_max;
        config.output_min = -out_max;
        config.integral_max = int_max;
        angle_pid_.set_config(config);
    }
    
    void setAngleTarget(float target_rad) {
        angle_pid_.set_target(target_rad);
    }
    
    void controlAngle(float dt) {
        if (!is_enabled_ || feedback_.error_code != 1) return;
        
        float torque = angle_pid_.update(feedback_.angle_rad, dt);
        
        if (torque > t_max_) torque = t_max_;
        else if (torque < t_min_) torque = t_min_;
        
        ctrlMit(angle_pid_.get_target(), 0.0f, 0.0f, 0.5f, torque);
    }

private:
    float uintToFloat(int x_int, float x_min, float x_max, int bits) {
        float span = x_max - x_min;
        return static_cast<float>(x_int) * span / static_cast<float>((1 << bits) - 1) + x_min;
    }

    int floatToUint(float x, float x_min, float x_max, int bits) {
        float span = x_max - x_min;
        return static_cast<int>((x - x_min) * static_cast<float>((1 << bits) - 1) / span);
    }

    void sendCANFrame(uint32_t id, const uint8_t* data) {
        CAN_TxHeaderTypeDef tx_header;
        tx_header.StdId = id;
        tx_header.IDE = CAN_ID_STD;
        tx_header.RTR = CAN_RTR_DATA;
        tx_header.DLC = 8;
        tx_header.TransmitGlobalTime = DISABLE;
        
        uint32_t mailbox;
        if (HAL_CAN_GetTxMailboxesFreeLevel(hcan_) > 0) {
            HAL_CAN_AddTxMessage(hcan_, &tx_header, const_cast<uint8_t*>(data), &mailbox);
        }
    }

    CAN_HandleTypeDef* hcan_;
    uint16_t feedback_id_;
    uint16_t send_id_;
    
    float p_min_, p_max_;
    float v_min_, v_max_;
    float t_min_, t_max_;
    float kp_min_, kp_max_;
    float kd_min_, kd_max_;
    
    DMMotorFeedback feedback_;
    uint32_t last_rx_time_;
    uint32_t rx_count_;
    uint8_t enable_step_;
    bool is_enabled_;
    
    PIDController angle_pid_;
};

}
}
