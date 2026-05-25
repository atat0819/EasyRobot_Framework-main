#pragma once

#include "../Core/InputProvider.hpp"
#include "../Core/FastTopic.hpp"
#include "../Core/Types.hpp"
#include "../Generated/topics.hpp"
#include "../Common/Utils.hpp"
#include <cstdint>
#include <cmath>

namespace ER {
namespace Providers {

struct GimbalInputConfig {
    TopicId remote_topic = TopicId::INVALID;
    TopicId imu_topic = TopicId::INVALID;
    float yaw_sensitivity = 1.0f;
    float pitch_sensitivity = 1.0f;
    float remote_deadzone = 0.05f;
    bool use_imu_yaw = false;
    float yaw_base_angle = 0.0f;
};

class GimbalInputProcessor : public Core::IInputProvider {
public:
    GimbalInputProcessor(const char* name, const GimbalInputConfig& config)
        : name_(name)
        , config_(config)
        , remote_topic_(nullptr)
        , imu_topic_(nullptr)
        , last_remote_time_(0)
        , target_imu_yaw_(0.0f)
        , last_imu_yaw_(0.0f)
        , imu_yaw_initialized_(false)
    {
        if (config_.remote_topic != TopicId::INVALID) {
            remote_topic_ = &get_topic<RemoteData>(config_.remote_topic);
        }
        
        if (config_.imu_topic != TopicId::INVALID) {
            imu_topic_ = &get_topic<IMUData>(config_.imu_topic);
        }
    }

    Core::InputCommand get_input() override {
        Core::InputCommand cmd;
        
        if (!remote_topic_) {
            cmd.valid = false;
            return cmd;
        }
        
        const RemoteData& remote = remote_topic_->read();
        cmd.timestamp = remote.timestamp;
        
        float yaw_input = apply_deadzone(
            normalize_remote_channel(remote.ch2), 
            config_.remote_deadzone
        );
        
        float pitch_input = apply_deadzone(
            normalize_remote_channel(remote.ch3), 
            config_.remote_deadzone
        );
        
        cmd.vx() = yaw_input * config_.yaw_sensitivity;
        cmd.vy() = pitch_input * config_.pitch_sensitivity;
        
        if (config_.use_imu_yaw && imu_topic_) {
            const IMUData& imu = imu_topic_->read();
            float current_imu_yaw = imu.angle[0];
            
            if (!imu_yaw_initialized_) {
                target_imu_yaw_ = current_imu_yaw;
                last_imu_yaw_ = current_imu_yaw;
                imu_yaw_initialized_ = true;
            }
            
            target_imu_yaw_ += cmd.vx() * 0.01f;
            target_imu_yaw_ = Utils::normalize_angle(target_imu_yaw_);
            
            cmd.channel4() = target_imu_yaw_;
            cmd.channel5() = current_imu_yaw;
            
            last_imu_yaw_ = current_imu_yaw;
        }
        
        cmd.s1() = remote.s1;
        cmd.s2() = remote.s2;
        cmd.valid = true;
        last_remote_time_ = remote.timestamp;
        
        return cmd;
    }

    bool is_valid() const override {
        if (!remote_topic_) {
            return false;
        }
        
        const RemoteData& remote = remote_topic_->read();
        uint32_t now = HAL_GetTick();
        return (now - remote.timestamp) < 100;
    }

    const char* get_name() const override {
        return name_;
    }

private:
    float normalize_remote_channel(int16_t value) {
        constexpr float MID = 1024.0f;
        constexpr float RANGE = 660.0f;
        return (static_cast<float>(value) - MID) / RANGE;
    }

    float apply_deadzone(float value, float deadzone) {
        if (std::abs(value) < deadzone) {
            return 0.0f;
        }
        return value;
    }

    const char* name_;
    GimbalInputConfig config_;
    FastTopic<RemoteData>* remote_topic_;
    FastTopic<IMUData>* imu_topic_;
    uint32_t last_remote_time_;
    
    float target_imu_yaw_;
    float last_imu_yaw_;
    bool imu_yaw_initialized_;
};

}
}
