#pragma once

#undef LOG_TAG
#define LOG_TAG "TestMotor"

#include "../Core/ModuleLifecycle.hpp"
#include "../Core/CANBus.hpp"
#include "../Core/Types.hpp"
#include "../Core/EasyLog.hpp"
#include <cstdint>

namespace ER {

class TestMotor_Stop : public ER_Module {
public:
    TestMotor_Stop() 
        : update_count_(0), bus_(nullptr), can_id_(0)
    {
        name = "Motor_Stop";
    }
    
    TestMotor_Stop(CAN_Bus* bus, uint16_t can_id, TopicId topic_fb, TopicId topic_cmd)
        : update_count_(0), bus_(bus), can_id_(can_id)
    {
        name = "Motor_Stop";
        (void)topic_fb;
        (void)topic_cmd;
    }
    
    TestMotor_Stop(TestMotor_Stop&& other) noexcept
        : update_count_(other.update_count_), bus_(other.bus_), can_id_(other.can_id_)
    {
        name = "Motor_Stop";
    }
    
    TestMotor_Stop& operator=(TestMotor_Stop&& other) noexcept {
        if (this != &other) {
            update_count_ = other.update_count_;
            bus_ = other.bus_;
            can_id_ = other.can_id_;
        }
        return *this;
    }
    
    bool on_init() {
        update_count_ = 0;
        LOG_D("on_init() called");
        LOG_D("State: UNINIT -> RUNNING");
        return true;
    }
    
    void on_update() {
        update_count_++;
        LOG_D("on_update() #%d, state=%d", 
                          update_count_, static_cast<int>(get_state()));
        
        if (update_count_ >= 5 && get_state() == ModuleState::RUNNING) {
            LOG_D(">>> TRIGGER STOP after 5 updates <<<");
            transition_to(ModuleState::STOPPED);
            on_stop();
        }
    }
    
    void on_error(uint32_t code) {
        LOG_D("on_error(0x%08X) called", code);
    }
    
    void on_stop() {
        LOG_D("on_stop() called - motor halted");
        LOG_D("State: RUNNING -> STOPPED");
    }
    
    bool on_resume() {
        LOG_D("on_resume() called");
        LOG_D("State: STOPPED -> RUNNING");
        update_count_ = 0;
        return true;
    }
    
    constexpr uint32_t get_frequency() const { return 1000; }

private:
    int update_count_;
    CAN_Bus* bus_;
    uint16_t can_id_;
};

class TestMotor_Error : public ER_Module {
public:
    TestMotor_Error() 
        : update_count_(0), bus_(nullptr), can_id_(0)
    {
        name = "Motor_Error";
    }
    
    TestMotor_Error(CAN_Bus* bus, uint16_t can_id, TopicId topic_fb, TopicId topic_cmd)
        : update_count_(0), bus_(bus), can_id_(can_id)
    {
        name = "Motor_Error";
        (void)topic_fb;
        (void)topic_cmd;
    }
    
    TestMotor_Error(TestMotor_Error&& other) noexcept
        : update_count_(other.update_count_), bus_(other.bus_), can_id_(other.can_id_)
    {
        name = "Motor_Error";
    }
    
    TestMotor_Error& operator=(TestMotor_Error&& other) noexcept {
        if (this != &other) {
            update_count_ = other.update_count_;
            bus_ = other.bus_;
            can_id_ = other.can_id_;
        }
        return *this;
    }
    
    bool on_init() {
        update_count_ = 0;
        LOG_D("on_init() called");
        LOG_D("State: UNINIT -> RUNNING");
        return true;
    }
    
    void on_update() {
        update_count_++;
        LOG_D("on_update() #%d, state=%d", 
                          update_count_, static_cast<int>(get_state()));
        
        if (update_count_ >= 5 && get_state() == ModuleState::RUNNING) {
            LOG_D(">>> TRIGGER ERROR after 5 updates <<<");
            set_error(0xDEAD);
            on_error(0xDEAD);
        }
    }
    
    void on_error(uint32_t code) {
        LOG_D("on_error(0x%08X) called", code);
        LOG_D("State: RUNNING -> ERROR");
        LOG_D("Motor safe shutdown (current=0)");
    }
    
    void on_stop() {
        LOG_D("on_stop() called");
    }
    
    bool on_resume() {
        LOG_D("on_resume() called - clearing error");
        error_code.store(0, std::memory_order_release);
        update_count_ = 0;
        return true;
    }
    
    constexpr uint32_t get_frequency() const { return 1000; }

private:
    int update_count_;
    CAN_Bus* bus_;
    uint16_t can_id_;
};

}
