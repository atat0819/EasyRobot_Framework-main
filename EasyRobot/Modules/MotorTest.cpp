#include "MotorTest.hpp"
#include "robot_factory.hpp"

#undef LOG_TAG
#define LOG_TAG "MotorTest"

#include "../Core/EasyLog.hpp"

extern "C" {
#include "EasyRobot_Plot.h"
}

namespace ER {
namespace Modules {

MotorTest::MotorTest(const char* name, Frequency freq)
    : BaseModule(name, freq),
      motor_feedback_(nullptr),
      pid_enabled_(false),
      last_update_time_(0)
{
}

MotorTest::MotorTest(const char* name, Frequency freq, const Config& config)
    : BaseModule(name, freq),
      config_(config),
      motor_feedback_(nullptr),
      pid_enabled_(false),
      last_update_time_(0)
{
    motor_feedback_topic_ = config.motor_feedback_topic;
    has_feedback_topic_ = (config.motor_feedback_topic != TopicId::INVALID);
    motor_command_topic_ = config.motor_command_topic;
    has_command_topic_ = (config.motor_command_topic != TopicId::INVALID);
}

bool MotorTest::on_init() {
    ER_Plot_Init();
    last_update_time_ = HAL_GetTick();

    // If config has PID params, auto-enable PID control
    if (has_command_topic_ && has_feedback_topic_) {
        PIDController::Config pid_cfg;
        pid_cfg.kp = config_.kp;
        pid_cfg.ki = config_.ki;
        pid_cfg.kd = config_.kd;
        pid_cfg.output_max = config_.output_max;
        pid_cfg.output_min = config_.output_min;
        pid_cfg.integral_max = config_.integral_max;
        pid_controller_.set_config(pid_cfg);
        pid_enabled_ = true;

        LOG_I("PID auto-configured: Kp=%.2f Ki=%.2f Kd=%.2f out=[%.0f,%.0f] int_max=%.0f",
            config_.kp, config_.ki, config_.kd,
            config_.output_min, config_.output_max, config_.integral_max);
        LOG_I("Max speed: %.1f RPM, deadzone: %.3f", config_.max_speed_rpm, config_.deadzone);
    }

    LOG_I("PID enabled: %d, has_cmd_topic: %d, has_remote: %d",
        pid_enabled_, has_command_topic_,
        config_.remote_topic != TopicId::INVALID);

    return true;
}

void MotorTest::on_update() {
    bool remote_connected = false;
    bool emergency_stop = false;

    // Read remote
    if (config_.remote_topic != TopicId::INVALID) {
        const RemoteData* remote = get_topic<RemoteData>(config_.remote_topic).subscribe();
        if (remote) {
            // Emergency stop: s1=0 (disconnected) or s1=1 (down position) -> STOP
            // s1=2 (mid) or s1=3 (up) -> allow control
            remote_connected = (remote->s1 == 2 || remote->s1 == 3);
            emergency_stop = (remote->s1 == 0 || remote->s1 == 1);

            if (remote_connected) {
                float stick = remote->right_y;  // -1.0 ~ 1.0
                stick = apply_deadzone(stick);
                float target_rpm = stick * config_.max_speed_rpm;
                pid_controller_.set_target(target_rpm);
            }
        }
    }

    // No remote data at all -> emergency stop
    if (config_.remote_topic != TopicId::INVALID && !remote_connected) {
        emergency_stop = true;
    }

    // Emergency stop: output zero current
    if (emergency_stop && has_command_topic_) {
        MotorCommand cmd{0};
        get_topic<MotorCommand>(motor_command_topic_).publish(cmd);
        pid_controller_.reset();
        return;
    }

    if (has_feedback_topic_) {
        motor_feedback_ = get_topic<MotorFeedback>(motor_feedback_topic_).subscribe();
        if (motor_feedback_) {
            float angle = (float)motor_feedback_->angle;
            float raw_speed = (float)motor_feedback_->speed;
            float torque = (float)motor_feedback_->torque;
            float temp = (float)motor_feedback_->temperature;

            // Convert raw speed to output shaft RPM
            // M3508: raw = rotor RPM, output_RPM = rotor_RPM / reduction_ratio
            float current_speed_rpm = raw_speed * config_.speed_scale;

            float target = 0.0f;
            float output = 0.0f;

            if (pid_enabled_ && has_command_topic_) {
                target = pid_controller_.get_target();

                // Zero-speed deadband: if target and speed both near 0, force output to 0
                // This prevents limit-cycle oscillation at standstill
                if (fabsf(target) < config_.zero_threshold_rpm &&
                    fabsf(current_speed_rpm) < config_.zero_threshold_rpm) {
                    MotorCommand cmd{0};
                    get_topic<MotorCommand>(motor_command_topic_).publish(cmd);
                    pid_controller_.reset();
                    last_update_time_ = HAL_GetTick();
                    ER_Plot_Send(target, current_speed_rpm, angle, temp, 0.0f, torque);
                    return;
                }

                uint32_t current_time = HAL_GetTick();

                if (last_update_time_ == 0) {
                    last_update_time_ = current_time;
                    return;
                }

                float dt = (current_time - last_update_time_) / 1000.0f;
                if (dt <= 0.0f || dt > 0.1f) {
                    last_update_time_ = current_time;
                    return;
                }

                output = pid_controller_.update(current_speed_rpm, dt);

                int16_t control_value = static_cast<int16_t>(output);
                MotorCommand cmd{control_value};
                get_topic<MotorCommand>(motor_command_topic_).publish(cmd);

                // PID debug log (every 100ms at 1000Hz = every 100 cycles)
                static uint32_t pid_log_counter = 0;
                if (++pid_log_counter >= 100) {
                    pid_log_counter = 0;
                    float error = pid_controller_.get_error();
                    float integral = pid_controller_.get_integral();
                    LOG_I("PID | T:%.1f RPM | F:%.1f RPM(raw:%d) | E:%.1f | I:%.1f | Out:%d",
                        target, current_speed_rpm, (int)raw_speed,
                        error, integral, (int)output);
                }

                last_update_time_ = current_time;
            }

            ER_Plot_Send(target, current_speed_rpm, angle, temp, output, torque);
        }
    }
}

void MotorTest::on_error(uint32_t error_code) {
    if (has_command_topic_) {
        MotorCommand cmd{0};
        get_topic<MotorCommand>(motor_command_topic_).publish(cmd);
    }
}

float MotorTest::apply_deadzone(float value) {
    if (value > -config_.deadzone && value < config_.deadzone) return 0.0f;
    return value;
}

void MotorTest::subscribe_motor_feedback(TopicId topic_id) {
    motor_feedback_topic_ = topic_id;
    has_feedback_topic_ = true;
}

void MotorTest::set_motor_command(TopicId topic_id, int16_t voltage) {
    motor_command_topic_ = topic_id;
    has_command_topic_ = true;

    MotorCommand cmd{voltage};
    get_topic<MotorCommand>(motor_command_topic_).publish(cmd);
}

void MotorTest::setup_pid(float kp, float ki, float kd, float output_max, float output_min, float integral_max) {
    PIDController::Config config;
    config.kp = kp;
    config.ki = ki;
    config.kd = kd;
    config.output_max = output_max;
    config.output_min = output_min;
    config.integral_max = integral_max;

    pid_controller_.set_config(config);

    int kp_int = (int)(kp * 100);
    int ki_int = (int)(ki * 100);
    int kd_int = (int)(kd * 100);

    LOG_D("PID configured: Kp=%d.%02d, Ki=%d.%02d, Kd=%d.%02d",
        kp_int / 100, kp_int % 100,
        ki_int / 100, ki_int % 100,
        kd_int / 100, kd_int % 100);
}

void MotorTest::set_target_speed_rpm(float target_rpm) {
    pid_controller_.set_target(target_rpm);

    int target_int = (int)(target_rpm * 10);
    LOG_D("Target speed set to: %d.%d RPM",
        target_int / 10, target_int % 10);
}

void MotorTest::enable_pid_control(bool enable) {
    pid_enabled_ = enable;
    if (enable) {
        pid_controller_.reset();
        last_update_time_ = HAL_GetTick();
    }
    LOG_I("PID control %s", enable ? "ENABLED" : "DISABLED");
}

void MotorTest::set_command_topic(TopicId topic_id) {
    motor_command_topic_ = topic_id;
    has_command_topic_ = true;
}

}
}
