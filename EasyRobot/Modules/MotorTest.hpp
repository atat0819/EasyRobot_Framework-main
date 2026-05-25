#pragma once

#include "../Core/BaseModule.hpp"
#include "../Core/FastTopic.hpp"
#include "../Algorithms/PIDController.hpp"
#include "topics.hpp"

namespace ER {
namespace Modules {

class MotorTest : public BaseModule {
public:
    struct Config {
        float max_speed_rpm = 30.0f;
        float deadzone = 0.05f;

        // Speed feedback scaling: output_rpm = raw_speed * speed_scale
        // M3508 + C620 (old DJI_M3508 driver): raw = rotor RPM → scale = 17.0/268.0 ≈ 0.0634
        // DJI_Motor driver (already converts): raw = output RPM → scale = 1.0
        float speed_scale = 17.0f / 268.0f;

        // PID (conservative defaults for M3508 speed control at 1000Hz)
        float kp = 1.0f;
        float ki = 0.01f;
        float kd = 0.0f;
        float output_max = 10000.0f;
        float output_min = -10000.0f;
        float integral_max = 500.0f;

        // Speed threshold: if |target| < this and |speed| < this, force output to 0
        // Prevents limit-cycle oscillation around zero
        float zero_threshold_rpm = 5.0f;

        TopicId remote_topic = TopicId::INVALID;
        TopicId motor_feedback_topic = TopicId::INVALID;
        TopicId motor_command_topic = TopicId::INVALID;
    };

    MotorTest(const char* name, Frequency freq);
    MotorTest(const char* name, Frequency freq, const Config& config);

    bool on_init() override;
    void on_update() override;
    void on_error(uint32_t error_code) override;

    // Legacy API (still works)
    void subscribe_motor_feedback(TopicId topic_id);
    void set_motor_command(TopicId topic_id, int16_t voltage);
    void setup_pid(float kp, float ki, float kd, float output_max, float output_min, float integral_max);
    void set_target_speed_rpm(float target_rpm);
    void enable_pid_control(bool enable);
    void set_command_topic(TopicId topic_id);

    const MotorFeedback* get_motor_feedback() const { return motor_feedback_; }

private:
    float apply_deadzone(float value);

    Config config_;
    TopicId motor_feedback_topic_;
    TopicId motor_command_topic_;
    const MotorFeedback* motor_feedback_;
    bool has_feedback_topic_ = false;
    bool has_command_topic_ = false;

    // PID控制器
    PIDController pid_controller_;
    bool pid_enabled_ = false;
    uint32_t last_update_time_ = 0;
};

}
}
