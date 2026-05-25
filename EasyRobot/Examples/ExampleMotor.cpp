#include "ExampleMotor.hpp"

namespace ER {
namespace Modules {

ExampleMotor::ExampleMotor(const char* name, Frequency freq)
    : BaseModule(name, freq)
    , target_current_(0.0f)
    , feedback_topic_id_(allocate_topic<MotorData>())
    , command_topic_id_(static_cast<TopicId>(0))
    , has_command_topic_(false)
{
    feedback_.position = 0.0f;
    feedback_.velocity = 0.0f;
    feedback_.torque = 0.0f;
    feedback_.target_current = 0.0f;
}

bool ExampleMotor::on_init() {
    transition_to(ModuleState::RUNNING);
    return true;
}

void ExampleMotor::on_update() {
    if (has_command_topic_) {
        const MotorData* cmd = get_topic<MotorData>(command_topic_id_).subscribe();
        if (cmd) {
            target_current_ = cmd->target_current;
        }
    }
    
    feedback_.target_current = target_current_;
    
    get_topic<MotorData>(feedback_topic_id_).publish(feedback_);
}

void ExampleMotor::on_error(uint32_t error_code) {
    BaseModule::on_error(error_code);
    target_current_ = 0.0f;
}

void ExampleMotor::set_target_current(float current) {
    if (current > 16384.0f) current = 16384.0f;
    if (current < -16384.0f) current = -16384.0f;
    target_current_ = current;
}

}
}
