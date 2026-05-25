#pragma once

#include "../Core/OutputTarget.hpp"
#include "../Core/FastTopic.hpp"
#include "../Core/Types.hpp"
#include <cstdint>

namespace ER {
namespace Providers {

class MotorOutputTarget : public Core::IOutputTarget {
public:
    MotorOutputTarget(const char* name,
                      TopicId cmd_topic_id,
                      size_t motor_count = 1)
        : name_(name)
        , motor_count_(motor_count)
    {
        for (size_t i = 0; i < motor_count_; i++) {
            cmd_topics_[i] = &get_topic<MotorCommand>(static_cast<TopicId>(static_cast<uint32_t>(cmd_topic_id) + i));
        }
    }

    void apply_output(const Core::OutputCommand& cmd) override {
        for (size_t i = 0; i < motor_count_ && i < 8; i++) {
            if (cmd_topics_[i] && cmd.valid) {
                MotorCommand motor_cmd;
                motor_cmd.current = static_cast<int16_t>(cmd[i]);
                cmd_topics_[i]->publish(motor_cmd);
            }
        }
    }

    size_t get_output_count() const override {
        return motor_count_;
    }

    const char* get_name() const override {
        return name_;
    }

private:
    const char* name_;
    size_t motor_count_;
    FastTopic<MotorCommand>* cmd_topics_[8] = {nullptr};
};

}
}
