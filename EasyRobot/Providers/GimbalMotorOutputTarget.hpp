#pragma once

#include "../Core/OutputTarget.hpp"
#include "../Core/FastTopic.hpp"
#include "../Core/Types.hpp"
#include "../Generated/topics.hpp"
#include "../Algorithms/GimbalAxis.hpp"
#include "../Algorithms/PIDController.hpp"
#include "../Common/Utils.hpp"
#include <cstdint>

namespace ER {
namespace Providers {

struct GimbalAxisConfig {
    const char* name = "Unknown";
    Algorithms::AxisControlMode mode = Algorithms::AxisControlMode::POSITION;
    PIDController::Config pid_config;
    TopicId fb_topic = TopicId::INVALID;
    TopicId cmd_topic = TopicId::INVALID;
    float output_max = 30000.0f;
    float output_min = -30000.0f;
    float position_offset = 0.0f;
    bool enabled = true;
};

class GimbalMotorOutputTarget : public Core::IOutputTarget {
public:
    GimbalMotorOutputTarget(const char* name, const GimbalAxisConfig& config)
        : name_(name)
        , config_(config)
        , motor_fb_(nullptr)
        , motor_cmd_(nullptr)
        , pid_(nullptr)
        , axis_(nullptr)
        , last_update_time_(0)
    {
        pid_ = new PIDController(config.pid_config);
        
        Algorithms::AxisConfig axis_cfg;
        axis_cfg.mode = config.mode;
        axis_cfg.position_controller = pid_;
        axis_cfg.output_max = config.output_max;
        axis_cfg.output_min = config.output_min;
        axis_cfg.position_offset = config.position_offset;
        axis_cfg.enabled = config.enabled;
        
        axis_ = new Algorithms::GimbalAxis(config.name, axis_cfg);
        
        if (config.fb_topic != TopicId::INVALID) {
            motor_fb_ = &get_topic<MotorFeedback>(config.fb_topic);
        }
        
        if (config.cmd_topic != TopicId::INVALID) {
            motor_cmd_ = &get_topic<MotorCommand>(config.cmd_topic);
        }
    }

    ~GimbalMotorOutputTarget() {
        if (pid_) {
            delete pid_;
            pid_ = nullptr;
        }
        if (axis_) {
            delete axis_;
            axis_ = nullptr;
        }
    }

    void apply_output(const Core::OutputCommand& cmd) override {
        if (!motor_cmd_ || !motor_fb_ || !axis_ || !cmd.valid) {
            return;
        }
        
        const MotorFeedback& fb = motor_fb_->read();
        
        Algorithms::AxisState state;
        state.position = static_cast<float>(fb.angle);
        state.velocity = static_cast<float>(fb.speed);
        state.torque = static_cast<float>(fb.torque);
        state.timestamp = fb.timestamp;
        
        float target_position = cmd[0];
        
        uint32_t now = HAL_GetTick();
        float dt = (now - last_update_time_) / 1000.0f;
        last_update_time_ = now;
        
        if (dt > 0.1f) {
            dt = 0.001f;
        }
        
        axis_->set_target_position(target_position);
        float output = axis_->update(state, dt);
        
        MotorCommand motor_cmd;
        motor_cmd.current = static_cast<int16_t>(output);
        motor_cmd_->publish(motor_cmd);
    }

    size_t get_output_count() const override {
        return 1;
    }

    const char* get_name() const override {
        return name_;
    }
    
    void set_target_position(float position) {
        if (axis_) {
            axis_->set_target_position(position);
        }
    }
    
    void set_target_velocity(float velocity) {
        if (axis_) {
            axis_->set_target_velocity(velocity);
        }
    }

private:
    const char* name_;
    GimbalAxisConfig config_;
    FastTopic<MotorFeedback>* motor_fb_;
    FastTopic<MotorCommand>* motor_cmd_;
    PIDController* pid_;
    Algorithms::GimbalAxis* axis_;
    uint32_t last_update_time_;
};

}
}
