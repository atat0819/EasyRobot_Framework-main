#pragma once

#undef LOG_TAG
#define LOG_TAG "GimbalAxis"

#include "../Core/BaseModule.hpp"
#include "../Core/IController.hpp"
#include "../Providers/GimbalInputProcessor.hpp"
#include "../Providers/GimbalMotorOutputTarget.hpp"
#include "../Core/FastTopic.hpp"
#include "../Core/Types.hpp"
#include "../Core/EasyLog.hpp"
#include "../Algorithms/PIDController.hpp"
#include <cstdint>
#include <cstring>
#include <vector>

extern "C" {
#include "stm32f4xx_hal.h"
}

namespace ER {
namespace Modules {

struct GimbalAxisContainerV2Config {
    uint8_t axis_count = 0;
    Providers::GimbalInputConfig input_config;
    Providers::GimbalAxisConfig axis_configs[4];
    
    float pitch_min_angle = 290.0f;
    float pitch_max_angle = 345.0f;
    float pitch_default_angle = 309.0f;
    bool pitch_limit_enabled = true;
    
    PIDController::Config imu_yaw_angle_pid_config;
    PIDController::Config imu_yaw_speed_pid_config;
};

class GimbalAxisContainerV2 : public BaseModule {
public:
    GimbalAxisContainerV2(const char* name, Frequency freq, 
                          const GimbalAxisContainerV2Config& config)
        : BaseModule(name, freq)
        , config_(config)
        , input_processor_(nullptr)
        , imu_yaw_angle_pid_(nullptr)
        , imu_yaw_speed_pid_(nullptr)
    {
    }

    ~GimbalAxisContainerV2() {
        if (input_processor_) {
            delete input_processor_;
            input_processor_ = nullptr;
        }
        
        for (auto* target : output_targets_) {
            if (target) {
                delete target;
            }
        }
        output_targets_.clear();
        
        if (imu_yaw_angle_pid_) {
            delete imu_yaw_angle_pid_;
            imu_yaw_angle_pid_ = nullptr;
        }
        
        if (imu_yaw_speed_pid_) {
            delete imu_yaw_speed_pid_;
            imu_yaw_speed_pid_ = nullptr;
        }
    }

    bool on_init() override {
        input_processor_ = new Providers::GimbalInputProcessor(
            "GimbalInput", 
            config_.input_config
        );
        
        for (int i = 0; i < config_.axis_count; i++) {
            auto* target = new Providers::GimbalMotorOutputTarget(
                config_.axis_configs[i].name,
                config_.axis_configs[i]
            );
            output_targets_.push_back(target);
        }
        
        if (config_.input_config.use_imu_yaw) {
            imu_yaw_angle_pid_ = new PIDController(config_.imu_yaw_angle_pid_config);
            imu_yaw_speed_pid_ = new PIDController(config_.imu_yaw_speed_pid_config);
        }
        
        LOG_I("Initialized with %d axes (New Architecture)", name, config_.axis_count);
        
        return true;
    }

    void on_update() override {
        if (!input_processor_ || output_targets_.empty()) {
            return;
        }
        
        Core::InputCommand input = input_processor_->get_input();
        if (!input.valid) {
            return;
        }
        
        if (config_.input_config.use_imu_yaw && output_targets_.size() >= 1) {
            float target_yaw = input.channel4();
            float current_yaw = input.channel5();
            
            float yaw_error = target_yaw - current_yaw;
            yaw_error = Utils::normalize_angle(yaw_error);
            
            uint32_t now = HAL_GetTick();
            float dt = 0.001f;
            
            float yaw_speed = imu_yaw_angle_pid_->update(0.0f, -yaw_error, dt);
            float yaw_output = imu_yaw_speed_pid_->update(yaw_speed, 0.0f, dt);
            
            Core::OutputCommand yaw_cmd;
            yaw_cmd[0] = yaw_output;
            yaw_cmd.valid = true;
            yaw_cmd.timestamp = input.timestamp;
            
            output_targets_[0]->apply_output(yaw_cmd);
        } else if (output_targets_.size() >= 1) {
            float yaw_target = input.vx();
            
            Core::OutputCommand yaw_cmd;
            yaw_cmd[0] = yaw_target * 1000.0f;
            yaw_cmd.valid = true;
            yaw_cmd.timestamp = input.timestamp;
            
            output_targets_[0]->apply_output(yaw_cmd);
        }
        
        if (output_targets_.size() >= 2) {
            float pitch_target = input.vy();
            
            Core::OutputCommand pitch_cmd;
            pitch_cmd[0] = pitch_target * 1000.0f;
            pitch_cmd.valid = true;
            pitch_cmd.timestamp = input.timestamp;
            
            output_targets_[1]->apply_output(pitch_cmd);
        }
    }

private:
    GimbalAxisContainerV2Config config_;
    Providers::GimbalInputProcessor* input_processor_;
    std::vector<Providers::GimbalMotorOutputTarget*> output_targets_;
    
    PIDController* imu_yaw_angle_pid_;
    PIDController* imu_yaw_speed_pid_;
};

}
}
