#pragma once

#undef LOG_TAG
#define LOG_TAG "Input"

#include "../Core/InputProvider.hpp"
#include "../Core/FastTopic.hpp"
#include "../Core/Types.hpp"
#include "../Generated/topics.hpp"
#include "../Core/EasyLog.hpp"
#include "../Common/Utils.hpp"
#include <cstdint>
#include <cmath>

namespace ER {
namespace Providers {

struct ChassisInputConfig {
    TopicId remote_topic = TopicId::INVALID;
    TopicId imu_topic = TopicId::INVALID;
    TopicId yaw_offset_topic = TopicId::INVALID;
    float max_vx = 6.0f;
    float max_vy = 6.0f;
    float max_vw = 10.0f;
    float remote_deadzone = 0.05f;
};

class ChassisInputProcessor : public Core::IInputProvider {
public:
    ChassisInputProcessor(const char* name, const ChassisInputConfig& config)
        : name_(name)
        , config_(config)
        , remote_topic_(nullptr)
        , imu_topic_(nullptr)
        , yaw_offset_topic_(nullptr)
        , last_remote_time_(0)
        , last_yaw_offset_time_(0)
    {
        if (config_.remote_topic != TopicId::INVALID) {
            remote_topic_ = &get_topic<RemoteData>(config_.remote_topic);
        }
        
        if (config_.imu_topic != TopicId::INVALID) {
            imu_topic_ = &get_topic<IMUData>(config_.imu_topic);
        }
        
        if (config_.yaw_offset_topic != TopicId::INVALID) {
            yaw_offset_topic_ = &get_topic<GimbalYawOffset>(config_.yaw_offset_topic);
        }
    }

    Core::InputCommand get_input() override {
        Core::InputCommand cmd;
        
        if (!remote_topic_) {
            cmd.s1() = 0;
            cmd.s2() = 0;
            cmd.valid = true;
            cmd.timestamp = HAL_GetTick();
            return cmd;
        }
        
        const RemoteData& remote = remote_topic_->read();
        uint32_t now = HAL_GetTick();
        
        if ((now - remote.timestamp) >= ER::Utils::Constants::DEFAULT_REMOTE_TIMEOUT_MS) {
            cmd.s1() = 0;
            cmd.s2() = 0;
            cmd.vx() = 0.0f;
            cmd.vy() = 0.0f;
            cmd.vw() = 0.0f;
            cmd.valid = true;
            cmd.timestamp = now;
            
            static uint32_t timeout_log_counter = 0;
            timeout_log_counter++;
            if (timeout_log_counter >= 500) {
                timeout_log_counter = 0;
                LOG_W("Remote timeout! Sending s1=0, s2=0 for emergency stop");
            }
            
            return cmd;
        }
        
        cmd.timestamp = remote.timestamp;
        
        float vx_raw = apply_deadzone(
            normalize_remote_channel(remote.ch3), 
            config_.remote_deadzone
        );
        
        float vy_raw = apply_deadzone(
            normalize_remote_channel(remote.ch2), 
            config_.remote_deadzone
        );
        
        float vw_raw = apply_deadzone(
            normalize_remote_channel(remote.ch0), 
            config_.remote_deadzone
        );
        
        cmd.vx() = vx_raw * config_.max_vx;
        cmd.vy() = vy_raw * config_.max_vy;
        cmd.vw() = vw_raw * config_.max_vw;
        
        cmd.s1() = remote.s1;
        cmd.s2() = remote.s2;
        
        if (yaw_offset_topic_) {
            const GimbalYawOffset& yaw_offset = yaw_offset_topic_->read();
            cmd.channel4() = yaw_offset.yaw_offset_rad;
            cmd.channel5() = yaw_offset.yaw_offset_deg;
            last_yaw_offset_time_ = yaw_offset.timestamp;
        }
        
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
        return (now - remote.timestamp) < ER::Utils::Constants::DEFAULT_REMOTE_TIMEOUT_MS;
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
        float sign = (value >= 0.0f) ? 1.0f : -1.0f;
        return sign * (std::abs(value) - deadzone) / (1.0f - deadzone);
    }

    const char* name_;
    ChassisInputConfig config_;
    FastTopic<RemoteData>* remote_topic_;
    FastTopic<IMUData>* imu_topic_;
    FastTopic<GimbalYawOffset>* yaw_offset_topic_;
    uint32_t last_remote_time_;
    uint32_t last_yaw_offset_time_;
};

}
}
