#pragma once

#include "../Core/BaseModule.hpp"
#include "../Core/FastTopic.hpp"

namespace ER {
namespace Modules {

struct MotorData {
    float position;
    float velocity;
    float torque;
    float target_current;
};

class ExampleMotor : public BaseModule {
public:
    ExampleMotor(const char* name, Frequency freq);
    
    bool on_init() override;
    void on_update() override;
    void on_error(uint32_t error_code) override;
    
    void set_target_current(float current);
    const MotorData& get_feedback() const { return feedback_; }
    
    void subscribe_from_topic(TopicId topic_id) {
        command_topic_id_ = topic_id;
        has_command_topic_ = true;
    }

private:
    MotorData feedback_;
    float target_current_;
    TopicId feedback_topic_id_;
    TopicId command_topic_id_;
    bool has_command_topic_ = false;
};

}
}
