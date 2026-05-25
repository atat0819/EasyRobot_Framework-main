#pragma once

#include "../Core/OutputTarget.hpp"
#include "../Core/FastTopic.hpp"
#include "../Core/Types.hpp"
#include "../Generated/topics.hpp"
#include "../Algorithms/PIDController.hpp"
#include "../Algorithms/IKinematicsSolver.hpp"
#include "../Algorithms/ChassisKinematics.hpp"
#include "../Algorithms/PowerControl.hpp"
#include "../Common/Utils.hpp"
#include <cstdint>

namespace ER {
namespace Providers {

struct ChassisMotorConfig {
    const char* name = "Unknown";
    PIDController::Config pid_config;
    TopicId fb_topic = TopicId::INVALID;
    TopicId cmd_topic = TopicId::INVALID;
    float output_max = 16000.0f;
    float output_min = -16000.0f;
};

class ChassisMotorOutputTarget : public Core::IOutputTarget {
public:
    static constexpr int MAX_WHEELS = ER_CHASSIS_MAX_WHEELS;
    
    ChassisMotorOutputTarget(const char* name, int wheel_count)
        : name_(name)
        , wheel_count_(wheel_count)
        , ik_(nullptr)
    {
        for (int i = 0; i < MAX_WHEELS; i++) {
            pid_[i] = nullptr;
            motor_fb_[i] = nullptr;
            motor_cmd_[i] = nullptr;
        }
    }

    ~ChassisMotorOutputTarget() {
        for (int i = 0; i < MAX_WHEELS; i++) {
            if (pid_[i]) {
                delete pid_[i];
                pid_[i] = nullptr;
            }
        }
        
        if (ik_) {
            delete ik_;
            ik_ = nullptr;
        }
    }

    void set_motor_config(int index, const ChassisMotorConfig& config) {
        if (index < 0 || index >= wheel_count_) {
            return;
        }
        
        if (pid_[index]) {
            delete pid_[index];
        }
        
        pid_[index] = new PIDController(config.pid_config);
        
        if (config.fb_topic != TopicId::INVALID) {
            motor_fb_[index] = &get_topic<MotorFeedback>(config.fb_topic);
        }
        
        if (config.cmd_topic != TopicId::INVALID) {
            motor_cmd_[index] = &get_topic<MotorCommand>(config.cmd_topic);
        }
    }

    void set_kinematics(Algorithms::IKinematicsSolver* ik) {
        if (ik_) {
            delete ik_;
        }
        ik_ = ik;
    }

    void apply_output(const Core::OutputCommand& cmd) override {
        if (!cmd.valid || !ik_) {
            return;
        }
        
        float vx = cmd[0];
        float vy = cmd[1];
        float vw = cmd[2];
        
        Algorithms::WheelOutput wheel_outputs[MAX_WHEELS];
        ik_->inverse_kinematics(vx, vy, vw, wheel_outputs);
        
        for (int i = 0; i < wheel_count_; i++) {
            if (!motor_fb_[i] || !motor_cmd_[i] || !pid_[i]) {
                continue;
            }
            
            const MotorFeedback& fb = motor_fb_[i]->read();
            
            float target_speed = wheel_outputs[i].speed;
            float current_speed = static_cast<float>(fb.speed);
            
            uint32_t now = HAL_GetTick();
            float dt = 0.001f;
            
            float output = pid_[i]->update(target_speed, current_speed, dt);
            
            MotorCommand motor_cmd;
            motor_cmd.current = static_cast<int16_t>(output);
            motor_cmd_[i]->publish(motor_cmd);
        }
    }

    size_t get_output_count() const override {
        return static_cast<size_t>(wheel_count_);
    }

    const char* get_name() const override {
        return name_;
    }

private:
    const char* name_;
    int wheel_count_;
    PIDController* pid_[MAX_WHEELS];
    FastTopic<MotorFeedback>* motor_fb_[MAX_WHEELS];
    FastTopic<MotorCommand>* motor_cmd_[MAX_WHEELS];
    Algorithms::IKinematicsSolver* ik_;
};

}
}
