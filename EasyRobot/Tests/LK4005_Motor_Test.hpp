#ifndef LK4005_MOTOR_TEST_HPP
#define LK4005_MOTOR_TEST_HPP

#undef LOG_TAG
#define LOG_TAG "LK4005"

#include "LK_Motor.hpp"
#include "../Core/CANBus.hpp"
#include "../Core/EasyLog.hpp"
#include "hardware_pool.hpp"

extern "C" {
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "main.h"
}

namespace ER {
namespace Tests {

class LK4005_CAN_Device : public CAN_Device {
public:
    LK4005_CAN_Device(CAN_Bus* bus, uint32_t rx_id, Drivers::LK4005_Motor* motor)
        : CAN_Device(bus, rx_id), motor_(motor) {}
    
    void on_can_rx(uint8_t* data, uint32_t len) override {
        if (motor_ && len >= 8) {
            motor_->parseData(data);
        }
    }
    
private:
    Drivers::LK4005_Motor* motor_;
};

class LK4005_Motor_Test {
private:
    CAN_Bus* can2_;
    Drivers::LK4005_Motor* motor_;
    LK4005_CAN_Device* can_device_;
    osTimerId_t timer_handle_;
    uint8_t step_;
    uint32_t loop_count_;
    
    LK4005_Motor_Test() : can2_(nullptr), motor_(nullptr), can_device_(nullptr), timer_handle_(nullptr), step_(0), loop_count_(0) {}
    LK4005_Motor_Test(const LK4005_Motor_Test&) = delete;
    LK4005_Motor_Test& operator=(const LK4005_Motor_Test&) = delete;
    
    static void timerCallback(void* arg) {
        auto* test = static_cast<LK4005_Motor_Test*>(arg);
        test->run();
    }
    
    void run() {
        loop_count_++;
        
        if (loop_count_ % 500 == 0) {
            motor_->printStatus();
        }
        
        if (loop_count_ % 2 == 0) {
            switch (step_) {
                case 0:
                    clearError();
                    step_ = 1;
                    break;
                case 1:
                    if (motor_->isConnected()) {
                        enable();
                        step_ = 2;
                    }
                    break;
                case 2:
                    if (motor_->isConnected() && motor_->getFeedback().cmd == 0x88) {
                        motor_->setIsEnabled(true);
                        step_ = 3;
                        LOG_I("Motor enabled successfully");
                    }
                    break;
                case 3:
                    if (motor_->isEnabled()) {
                        static int16_t torque = 0;
                        static int dir = 1;
                        
                        torque += dir * 10;
                        if (torque > 500) dir = -1;
                        if (torque < -500) dir = 1;
                        
                        ctrlTorque(torque);
                    }
                    break;
            }
        }
    }

public:
    static LK4005_Motor_Test& instance() {
        static LK4005_Motor_Test inst;
        return inst;
    }
    
    void init() {
        auto* can2 = HardwarePool::get_can_bus("CAN_2");
        if (!can2) {
            LOG_E("CAN_2 not found!");
            return;
        }
        
        can2_ = can2;
        
        motor_ = new Drivers::LK4005_Motor("LK4005_1", 1);
        
        can_device_ = new LK4005_CAN_Device(can2_, motor_->getCanId(), motor_);
        
        LOG_I("Motor registered, CAN ID: 0x%03X", motor_->getCanId());
        
        osTimerAttr_t timer_attr = {
            .name = "LK4005_Timer"
        };
        
        timer_handle_ = osTimerNew(timerCallback, osTimerPeriodic, this, &timer_attr);
        if (timer_handle_) {
            osTimerStart(timer_handle_, 1);
            LOG_I("1kHz timer started");
        }
    }
    
    void enable() {
        if (!can2_ || !motor_) return;
        
        uint8_t data[8] = {0x88, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        can2_->send(motor_->getSendCanId(), data, 8);
        LOG_I("Enable command sent");
    }
    
    void disable() {
        if (!can2_ || !motor_) return;
        
        uint8_t data[8] = {0x81, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        can2_->send(motor_->getSendCanId(), data, 8);
        LOG_I("Disable command sent");
        motor_->setIsEnabled(false);
    }
    
    void clearError() {
        if (!can2_ || !motor_) return;
        
        uint8_t data[8] = {0x9B, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        can2_->send(motor_->getSendCanId(), data, 8);
        LOG_I("Clear error command sent");
    }
    
    void setReply() {
        if (!can2_ || !motor_) return;
        
        uint8_t data[8] = {0x9C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        can2_->send(motor_->getSendCanId(), data, 8);
    }
    
    void ctrlTorque(int16_t torque) {
        if (!can2_ || !motor_ || !motor_->isEnabled()) return;
        
        if (torque > 2048) torque = 2048;
        if (torque < -2048) torque = -2048;
        
        uint8_t data[8] = {
            0xA1,
            0x00,
            0x00,
            0x00,
            (uint8_t)(torque & 0xFF),
            (uint8_t)((torque >> 8) & 0xFF),
            0x00,
            0x00
        };
        can2_->send(motor_->getSendCanId(), data, 8);
    }
    
    void ctrlPosition(int32_t angle, uint16_t speed) {
        if (!can2_ || !motor_ || !motor_->isEnabled()) return;
        
        uint32_t encoder_value = angle * 100;
        
        uint8_t data[8] = {
            0xA4,
            0x00,
            (uint8_t)(speed & 0xFF),
            (uint8_t)((speed >> 8) & 0xFF),
            (uint8_t)(encoder_value & 0xFF),
            (uint8_t)((encoder_value >> 8) & 0xFF),
            (uint8_t)((encoder_value >> 16) & 0xFF),
            (uint8_t)((encoder_value >> 24) & 0xFF)
        };
        can2_->send(motor_->getSendCanId(), data, 8);
    }
    
    Drivers::LK4005_Motor* getMotor() { return motor_; }
};

}
}

#endif
