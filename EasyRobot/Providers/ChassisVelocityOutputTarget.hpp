#pragma once

#include "../Core/OutputTarget.hpp"
#include "../Core/FastTopic.hpp"
#include "../Core/Types.hpp"
#include "../Generated/topics.hpp"
#include "../Algorithms/ChassisBehavior.hpp"
#include <cstdint>

namespace ER {
namespace Providers {

class ChassisVelocityOutputTarget : public Core::IOutputTarget {
public:
    ChassisVelocityOutputTarget(const char* name, TopicId cmd_topic)
        : name_(name)
        , cmd_topic_(nullptr)
    {
        if (cmd_topic != TopicId::INVALID) {
            cmd_topic_ = &get_topic<Algorithms::ChassisVelocityCmd>(cmd_topic);
        }
    }

    void apply_output(const Core::OutputCommand& cmd) override {
        if (!cmd_topic_ || !cmd.valid) {
            return;
        }
        
        Algorithms::ChassisVelocityCmd vel_cmd;
        vel_cmd.vx = cmd[0];
        vel_cmd.vy = cmd[1];
        vel_cmd.vw = cmd[2];
        vel_cmd.timestamp = cmd.timestamp;
        
        cmd_topic_->publish(vel_cmd);
    }

    size_t get_output_count() const override {
        return 3;
    }

    const char* get_name() const override {
        return name_;
    }

private:
    const char* name_;
    FastTopic<Algorithms::ChassisVelocityCmd>* cmd_topic_;
};

}
}
