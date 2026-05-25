#pragma once

#include "../Core/InputProvider.hpp"
#include "../Core/FastTopic.hpp"
#include "../Drivers/DT7_Remote.hpp"
#include <cstdint>

namespace ER {
namespace Providers {

class RemoteInputProvider : public Core::IInputProvider {
public:
    RemoteInputProvider(const char* name, 
                        TopicId remote_topic_id,
                        float deadzone = 0.05f)
        : name_(name)
        , remote_topic_(&get_topic<RemoteData>(remote_topic_id))
        , deadzone_(deadzone)
        , last_valid_time_(0)
    {
    }

    Core::InputCommand get_input() override {
        Core::InputCommand cmd;
        
        if (!remote_topic_) {
            cmd.valid = false;
            return cmd;
        }
        
        const RemoteData& data = remote_topic_->read();
        cmd.timestamp = data.timestamp;
        cmd.s1() = data.s1;
        cmd.s2() = data.s2;
        
        cmd.vx() = apply_deadzone(normalize_channel(data.ch2), deadzone_);
        cmd.vy() = apply_deadzone(normalize_channel(data.ch3), deadzone_);
        cmd.vw() = apply_deadzone(normalize_channel(data.ch0), deadzone_);
        cmd.channel4() = apply_deadzone(normalize_channel(data.ch1), deadzone_);
        cmd.channel5() = apply_deadzone(normalize_channel(data.scroll), deadzone_);
        cmd.channel6() = apply_deadzone(normalize_channel(data.scroll), deadzone_);
        
        cmd.valid = true;
        last_valid_time_ = data.timestamp;
        
        return cmd;
    }

    bool is_valid() const override {
        if (!remote_topic_) {
            return false;
        }
        
        const RemoteData& data = remote_topic_->read();
        uint32_t now = HAL_GetTick();
        return (now - data.timestamp) < 100;
    }

    const char* get_name() const override {
        return name_;
    }

private:
    float normalize_channel(int16_t value) {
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
    FastTopic<RemoteData>* remote_topic_;
    float deadzone_;
    uint32_t last_valid_time_;
};

}
}
