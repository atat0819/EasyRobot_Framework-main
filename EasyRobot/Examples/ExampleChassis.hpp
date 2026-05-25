#pragma once

#include "../Core/BaseModule.hpp"
#include "../Core/FastTopic.hpp"
#include "ExampleMotor.hpp"

namespace ER {
namespace Modules {

struct ControlCommand {
    float vx;
    float vy;
    float omega;
};

class ExampleChassis : public BaseModule {
public:
    ExampleChassis(const char* name, Frequency freq);
    
    bool on_init() override;
    void on_update() override;
    
    void set_velocity(float vx, float vy, float omega);

private:
    void kinematics_solve(float vx, float vy, float omega);
    
    float vx_;
    float vy_;
    float omega_;
    
    TopicId motor_fl_topic_id_;
    TopicId motor_fr_topic_id_;
    TopicId motor_bl_topic_id_;
    TopicId motor_br_topic_id_;
};

}
}
