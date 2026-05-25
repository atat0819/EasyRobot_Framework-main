#include "ExampleChassis.hpp"
#include <cmath>

namespace ER {
namespace Modules {

ExampleChassis::ExampleChassis(const char* name, Frequency freq)
    : BaseModule(name, freq)
    , vx_(0.0f)
    , vy_(0.0f)
    , omega_(0.0f)
    , motor_fl_topic_id_(allocate_topic<MotorData>())
    , motor_fr_topic_id_(allocate_topic<MotorData>())
    , motor_bl_topic_id_(allocate_topic<MotorData>())
    , motor_br_topic_id_(allocate_topic<MotorData>())
{
}

bool ExampleChassis::on_init() {
    transition_to(ModuleState::RUNNING);
    return true;
}

void ExampleChassis::on_update() {
    kinematics_solve(vx_, vy_, omega_);
}

void ExampleChassis::set_velocity(float vx, float vy, float omega) {
    vx_ = vx;
    vy_ = vy;
    omega_ = omega;
}

static inline bool is_valid_float(float v) {
    return !std::isnan(v) && !std::isinf(v);
}

static inline float clamp(float v, float min_v, float max_v) {
    if (!is_valid_float(v)) return 0.0f;
    if (v < min_v) return min_v;
    if (v > max_v) return max_v;
    return v;
}

void ExampleChassis::kinematics_solve(float vx, float vy, float omega) {
    if (!is_valid_float(vx) || !is_valid_float(vy) || !is_valid_float(omega)) {
        vx = 0.0f;
        vy = 0.0f;
        omega = 0.0f;
    }
    
    const float wheel_radius = 0.05f;
    const float wheelbase_x = 0.2f;
    const float wheelbase_y = 0.2f;
    const float max_wheel_speed = 10.0f;
    const float max_current = 16384.0f;
    
    float v1 = (vx - vy - omega * (wheelbase_x + wheelbase_y)) / wheel_radius;
    float v2 = (vx + vy + omega * (wheelbase_x + wheelbase_y)) / wheel_radius;
    float v3 = (vx + vy - omega * (wheelbase_x + wheelbase_y)) / wheel_radius;
    float v4 = (vx - vy + omega * (wheelbase_x + wheelbase_y)) / wheel_radius;
    
    v1 = clamp(v1, -max_wheel_speed, max_wheel_speed);
    v2 = clamp(v2, -max_wheel_speed, max_wheel_speed);
    v3 = clamp(v3, -max_wheel_speed, max_wheel_speed);
    v4 = clamp(v4, -max_wheel_speed, max_wheel_speed);
    
    MotorData cmd;
    
    cmd.velocity = v1;
    cmd.target_current = clamp(v1 * 100.0f, -max_current, max_current);
    get_topic<MotorData>(motor_fl_topic_id_).publish(cmd);
    
    cmd.velocity = v2;
    cmd.target_current = clamp(v2 * 100.0f, -max_current, max_current);
    get_topic<MotorData>(motor_fr_topic_id_).publish(cmd);
    
    cmd.velocity = v3;
    cmd.target_current = clamp(v3 * 100.0f, -max_current, max_current);
    get_topic<MotorData>(motor_bl_topic_id_).publish(cmd);
    
    cmd.velocity = v4;
    cmd.target_current = clamp(v4 * 100.0f, -max_current, max_current);
    get_topic<MotorData>(motor_br_topic_id_).publish(cmd);
}

}
}
