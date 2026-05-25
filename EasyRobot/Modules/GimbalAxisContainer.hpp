#pragma once

#include "../Core/BaseModule.hpp"
#include "../Core/FastTopic.hpp"
#include "../Core/Types.hpp"
#include "../Core/FrameworkConfig.hpp"
#include "topics.hpp"
#include "../Algorithms/GimbalAxis.hpp"
#include "../Algorithms/PIDController.hpp"
#include "../Algorithms/Feedforward.hpp"
#include <cstdint>
#include <cstring>

namespace ER {
namespace Modules {

struct AxisTopicBinding {
    TopicId fb_topic = TopicId::INVALID;
    TopicId cmd_topic = TopicId::INVALID;
};

struct GimbalAxisContainerConfig {
    uint8_t axis_count = 0;
    Algorithms::AxisConfig axis_configs[ER_GIMBAL_MAX_AXES];
    AxisTopicBinding axis_bindings[ER_GIMBAL_MAX_AXES];
    const char* axis_names[ER_GIMBAL_MAX_AXES] = {nullptr, nullptr, nullptr, nullptr};
    PIDController::Config pid_configs[ER_GIMBAL_MAX_AXES];
    TopicId remote_topic = TopicId::INVALID;
    TopicId imu_topic = TopicId::INVALID;
    TopicId yaw_offset_topic = TopicId::INVALID;
    float yaw_sensitivity = 1.0f;
    float pitch_sensitivity = 1.0f;
    float max_yaw_speed = 10.0f;
    float max_pitch_speed = 10.0f;
    float remote_deadzone = 0.05f;
    float pitch1_fixed_angle = 0.0f;
    float pitch_min_angle = 290.0f;
    float pitch_max_angle = 345.0f;
    float pitch_default_angle = 309.0f;
    bool pitch_limit_enabled = true;
    bool use_imu_yaw = false;
    float yaw_base_angle = 0.0f;
    PIDController::Config imu_yaw_angle_pid_config;
    PIDController::Config imu_yaw_speed_pid_config;
};

class GimbalAxisContainer : public BaseModule {
public:
    static constexpr uint8_t MAX_AXES = ER_GIMBAL_MAX_AXES;

    GimbalAxisContainer(const char* name, Frequency freq, 
                        const GimbalAxisContainerConfig& config)
        : BaseModule(name, freq)
        , config_(config)
        , remote_topic_(nullptr)
        , imu_topic_(nullptr)
        , yaw_offset_topic_(nullptr)
        , imu_yaw_angle_pid_(nullptr)
        , imu_yaw_speed_pid_(nullptr)
        , last_update_time_(0)
        , last_remote_time_(0)
        , target_imu_yaw_(0.0f)
        , last_imu_yaw_(0.0f)
        , imu_yaw_initialized_(false)
    {
        for (int i = 0; i < MAX_AXES; i++) {
            axes_[i] = nullptr;
            motor_fb_[i] = nullptr;
            motor_cmd_[i] = nullptr;
            pid_controllers_[i] = nullptr;
        }
    }

    ~GimbalAxisContainer() {
        for (int i = 0; i < MAX_AXES; i++) {
            if (axes_[i]) {
                delete axes_[i];
                axes_[i] = nullptr;
            }
            if (pid_controllers_[i]) {
                delete pid_controllers_[i];
                pid_controllers_[i] = nullptr;
            }
        }
    }

    GimbalAxisContainer(GimbalAxisContainer&& other) noexcept
        : BaseModule(std::move(other))
        , config_(other.config_)
        , remote_topic_(other.remote_topic_)
        , last_update_time_(other.last_update_time_)
    {
        for (int i = 0; i < MAX_AXES; i++) {
            axes_[i] = other.axes_[i];
            motor_fb_[i] = other.motor_fb_[i];
            motor_cmd_[i] = other.motor_cmd_[i];
            other.axes_[i] = nullptr;
            other.motor_fb_[i] = nullptr;
            other.motor_cmd_[i] = nullptr;
        }
        other.remote_topic_ = nullptr;
    }

    GimbalAxisContainer& operator=(GimbalAxisContainer&& other) noexcept {
        if (this != &other) {
            BaseModule::operator=(std::move(other));
            config_ = other.config_;
            remote_topic_ = other.remote_topic_;
            last_update_time_ = other.last_update_time_;
            
            for (int i = 0; i < MAX_AXES; i++) {
                if (axes_[i]) {
                    delete axes_[i];
                }
                axes_[i] = other.axes_[i];
                motor_fb_[i] = other.motor_fb_[i];
                motor_cmd_[i] = other.motor_cmd_[i];
                other.axes_[i] = nullptr;
                other.motor_fb_[i] = nullptr;
                other.motor_cmd_[i] = nullptr;
            }
            other.remote_topic_ = nullptr;
        }
        return *this;
    }

    GimbalAxisContainer(const GimbalAxisContainer&) = delete;
    GimbalAxisContainer& operator=(const GimbalAxisContainer&) = delete;

    bool on_init() override {
        for (int i = 0; i < config_.axis_count; i++) {
            const char* axis_name = config_.axis_names[i] ? 
                config_.axis_names[i] : "Unknown";
            
            pid_controllers_[i] = new PIDController(config_.pid_configs[i]);
            pid_controllers_[i]->set_debug(true, 500, axis_name);
            
            Algorithms::AxisConfig axis_cfg = config_.axis_configs[i];
            
            if (axis_cfg.mode == Algorithms::AxisControlMode::VELOCITY) {
                axis_cfg.velocity_controller = pid_controllers_[i];
            } else {
                axis_cfg.position_controller = pid_controllers_[i];
            }
            
            axes_[i] = new Algorithms::GimbalAxis(axis_name, axis_cfg);
            
            if (config_.axis_bindings[i].fb_topic != TopicId::INVALID) {
                motor_fb_[i] = &get_topic<MotorFeedback>(config_.axis_bindings[i].fb_topic);
                // LOG_D("Axis[%d] '%s' FB Topic: %s", 
                //     i, axis_name, get_topic_name(config_.axis_bindings[i].fb_topic));
            }
            
            if (config_.axis_bindings[i].cmd_topic != TopicId::INVALID) {
                motor_cmd_[i] = &get_topic<MotorCommand>(config_.axis_bindings[i].cmd_topic);
                // LOG_D("Axis[%d] '%s' CMD Topic: %s", 
                //     i, axis_name, get_topic_name(config_.axis_bindings[i].cmd_topic));
            }
            
            // LOG_D("Axis[%d] PID: kp=%.1f ki=%.1f kd=%.1f",
            //     i, config_.pid_configs[i].kp, config_.pid_configs[i].ki, 
            //     config_.pid_configs[i].kd);
        }
        
        if (config_.remote_topic != TopicId::INVALID) {
            remote_topic_ = &get_topic<RemoteData>(config_.remote_topic);
            // LOG_D("Remote Topic: %s",
            //     get_topic_name(config_.remote_topic));
        }
        
        if (config_.imu_topic != TopicId::INVALID) {
            imu_topic_ = &get_topic<IMUData>(config_.imu_topic);
            // LOG_D("IMU Topic: %s",
            //     get_topic_name(config_.imu_topic));
        }
        
        if (config_.yaw_offset_topic != TopicId::INVALID) {
            yaw_offset_topic_ = &get_topic<GimbalYawOffset>(config_.yaw_offset_topic);
            LOG_I("YawOffset Topic: %s",
                get_topic_name(config_.yaw_offset_topic));
        }
        
        if (config_.use_imu_yaw && config_.imu_topic != TopicId::INVALID) {
            imu_yaw_angle_pid_ = new PIDController(config_.imu_yaw_angle_pid_config);
            imu_yaw_speed_pid_ = new PIDController(config_.imu_yaw_speed_pid_config);
            imu_yaw_angle_pid_->set_debug(true, 500, "imu_yaw_angle");
            LOG_I("IMU Yaw Angle PID: kp=%.1f ki=%.1f kd=%.1f", 
                config_.imu_yaw_angle_pid_config.kp, config_.imu_yaw_angle_pid_config.ki, 
                config_.imu_yaw_angle_pid_config.kd);
            LOG_I("IMU Yaw Speed PID: kp=%.1f ki=%.1f kd=%.1f", 
                config_.imu_yaw_speed_pid_config.kp, config_.imu_yaw_speed_pid_config.ki, 
                config_.imu_yaw_speed_pid_config.kd);
        }
        
        return true;
    }

    void on_update() override {
        uint32_t now = HAL_GetTick();
        float dt = 0.001f;
        if (last_update_time_ != 0) {
            dt = static_cast<float>(now - last_update_time_) * 0.001f;
            if (dt <= 0.0f || dt > 0.1f) dt = 0.001f;
        }
        last_update_time_ = now;
        
        if (yaw_offset_topic_) {
            for (int i = 0; i < config_.axis_count; i++) {
                if (strcmp(config_.axis_names[i], "yaw") == 0 && motor_fb_[i]) {
                    const MotorFeedback* fb = motor_fb_[i]->subscribe();
                    if (fb && (now - fb->timestamp < ER::Utils::Constants::DEFAULT_MOTOR_TIMEOUT_MS)) {
                        int32_t current_enc = static_cast<int32_t>(fb->angle);
                        int32_t base_enc = static_cast<int32_t>(config_.yaw_base_angle);
                        int32_t enc_diff = current_enc - base_enc;
                        if (enc_diff > 4096) enc_diff -= 8192;
                        if (enc_diff < -4096) enc_diff += 8192;
                        float yaw_offset_deg = static_cast<float>(enc_diff) * ER::Utils::Constants::DJI_ENCODER_TO_DEG;
                        
                        GimbalYawOffset offset;
                        offset.yaw_offset_deg = yaw_offset_deg;
                        offset.yaw_offset_rad = ER::Utils::deg_to_rad(yaw_offset_deg);
                        offset.timestamp = now;
                        yaw_offset_topic_->publish(offset);
                        
                        static uint32_t yaw_log_counter = 0;
                        yaw_log_counter++;
                        if (yaw_log_counter >= 500) {
                            yaw_log_counter = 0;
                            LOG_D("YawOffset: enc=%d base=%d diff=%d deg=%d",
                                current_enc, base_enc, enc_diff, 
                                static_cast<int>(yaw_offset_deg));
                        }
                    }
                    break;
                }
            }
        }
        
        bool emergency_stop = false;
        float yaw_delta_enc = 0.0f;
        float pitch_delta_enc = 0.0f;
        float yaw_speed_deg = 0.0f;
        
        if (remote_topic_) {
            const RemoteData* remote = remote_topic_->subscribe();
            if (remote && (now - remote->timestamp < ER::Utils::Constants::DEFAULT_REMOTE_TIMEOUT_MS)) {
                static bool log_once = false;
                static bool log_once_disconnect = false;
                
                if (remote->s1 == 0 && remote->s2 == 0) {
                    emergency_stop = true;
                    if (!log_once_disconnect) {
                        // LOG_E("EMERGENCY STOP! s1=0, s2=0 (Remote disconnected)");
                        log_once_disconnect = true;
                    }
                } else if (remote->s1 == 2) {
                    emergency_stop = true;
                    if (!log_once) {
                        LOG_E("EMERGENCY STOP (s1=2)");
                        log_once = true;
                    }
                } else {
                    log_once = false;
                    log_once_disconnect = false;
                }
                
                auto apply_deadzone = [this](float value) -> float {
                    if (fabsf(value) < config_.remote_deadzone) {
                        return 0.0f;
                    }
                    float sign = (value >= 0.0f) ? 1.0f : -1.0f;
                    return sign * (fabsf(value) - config_.remote_deadzone) / (1.0f - config_.remote_deadzone);
                };
                
                yaw_speed_deg = apply_deadzone(remote->left_x) * config_.yaw_sensitivity * config_.max_yaw_speed;
                float pitch_speed = apply_deadzone(remote->left_y) * config_.pitch_sensitivity * config_.max_pitch_speed;
                
                yaw_delta_enc = yaw_speed_deg * dt * ER::Utils::Constants::DEG_TO_DJI_ENCODER;
                pitch_delta_enc = pitch_speed * dt * ER::Utils::Constants::DEG_TO_DJI_ENCODER;
                
                static uint32_t remote_log_counter = 0;
                remote_log_counter++;
                if (remote_log_counter <= 5 || remote_log_counter % 200 == 0) {
                    int yaw_x10 = static_cast<int>(yaw_speed_deg * 10);
                    int pitch_x10 = static_cast<int>(pitch_speed * 10);
                    LOG_D("Remote: s1=%d s2=%d yaw_speed=%d.%d pitch_speed=%d.%d",
                        remote->s1, remote->s2,
                        yaw_x10 / 10, yaw_x10 >= 0 ? (yaw_x10 % 10) : (-yaw_x10 % 10),
                        pitch_x10 / 10, pitch_x10 >= 0 ? (pitch_x10 % 10) : (-pitch_x10 % 10));
                }
            } else {
                static uint32_t timeout_log_counter = 0;
                timeout_log_counter++;
                if (timeout_log_counter >= 500) {
                    timeout_log_counter = 0;
                    LOG_W("Remote timeout or not connected");
                }
                stop_all_axes();
                return;
            }
        }
        
        if (emergency_stop) {
            stop_all_axes();
            return;
        }
        
        for (int i = 0; i < config_.axis_count; i++) {
            if (!axes_[i] || !motor_fb_[i] || !motor_cmd_[i]) continue;
            
            const MotorFeedback* fb = motor_fb_[i]->subscribe();
            if (!fb || (now - fb->timestamp > ER::Utils::Constants::DEFAULT_MOTOR_TIMEOUT_MS)) {
                MotorCommand cmd{0};
                motor_cmd_[i]->publish(cmd);
                continue;
            }
            
            Algorithms::AxisState state;
            state.position = static_cast<float>(fb->angle);
            state.velocity = static_cast<float>(fb->speed);
            state.torque = static_cast<float>(fb->torque);
            state.timestamp = fb->timestamp;
            
            const char* axis_name = config_.axis_names[i] ? config_.axis_names[i] : "";
            
            if (!axes_[i]->is_initialized()) {
                if (config_.axis_configs[i].mode == Algorithms::AxisControlMode::VELOCITY) {
                    axes_[i]->set_target_velocity(0.0f);
                    axes_[i]->set_initialized(true);
                    LOG_I("%s: initialized in VELOCITY mode",
                        axis_name);
                    continue;
                }
                
                if (state.position < 100.0f) {
                    MotorCommand cmd{0};
                    motor_cmd_[i]->publish(cmd);
                    continue;
                }
                
                int pos_int = static_cast<int>(state.position);
                LOG_D("%s: initializing with position=%d",
                    axis_name, pos_int);
                    
                if (strcmp(axis_name, "pitch") == 0 || strcmp(axis_name, "pitch1") == 0) {
                    if (config_.pitch_limit_enabled) {
                        int pitch_default_enc = static_cast<int>(config_.pitch_default_angle * ER::Utils::Constants::DEG_TO_DJI_ENCODER);
                        axes_[i]->set_target_position(static_cast<float>(pitch_default_enc));
                        LOG_I("Pitch initialized to default: %d deg (encoder: %d)",
                            static_cast<int>(config_.pitch_default_angle), pitch_default_enc);
                    } else {
                        axes_[i]->set_target_position(state.position);
                        LOG_I("%s initialized to current: %d",
                            axis_name, pos_int);
                    }
                } else {
                    axes_[i]->set_target_position(state.position);
                    LOG_I("%s initialized to current: %d",
                        axis_name, pos_int);
                }
                
                int verify_target = static_cast<int>(axes_[i]->get_target_position());
                LOG_D("%s: target set to %d (verify)",
                    axis_name, verify_target);
                    
                axes_[i]->set_initialized(true);
            }
            
            if (strcmp(axis_name, "yaw") == 0) {
                if (config_.use_imu_yaw && imu_yaw_angle_pid_ && imu_yaw_speed_pid_ && imu_topic_) {
                    const IMUData* imu = imu_topic_->subscribe();
                    if (imu && (now - imu->timestamp < ER::Utils::Constants::DEFAULT_IMU_TIMEOUT_MS)) {
                        float current_imu_yaw = imu->angle[2];
                        float current_yaw_speed = imu->gyro[2];
                        
                        if (!imu_yaw_initialized_) {
                            target_imu_yaw_ = current_imu_yaw;
                            last_imu_yaw_ = current_imu_yaw;
                            imu_yaw_initialized_ = true;
                            LOG_I("IMU Yaw initialized to: %d deg",
                                static_cast<int>(target_imu_yaw_));
                        }
                        
                        float imu_yaw_delta = current_imu_yaw - last_imu_yaw_;
                        if (imu_yaw_delta > 180.0f) {
                            target_imu_yaw_ -= 360.0f;
                        } else if (imu_yaw_delta < -180.0f) {
                            target_imu_yaw_ += 360.0f;
                        }
                        last_imu_yaw_ = current_imu_yaw;
                        
                        target_imu_yaw_ -= yaw_speed_deg * dt;
                        
                        float yaw_error = target_imu_yaw_ - current_imu_yaw;
                        while (yaw_error > 180.0f) yaw_error -= 360.0f;
                        while (yaw_error < -180.0f) yaw_error += 360.0f;
                        
                        float target_speed = imu_yaw_angle_pid_->update(0.0f, -yaw_error, dt);
                        
                        float speed_error = target_speed - current_yaw_speed;
                        float output = imu_yaw_speed_pid_->update(0.0f, -speed_error, dt);
                        
                        static uint32_t imu_yaw_log_counter = 0;
                        imu_yaw_log_counter++;
                        if (imu_yaw_log_counter >= 500) {
                            imu_yaw_log_counter = 0;
                            LOG_D("[imu_yaw] T:%d C:%d E:%d TS:%d CS:%d Out:%d",
                                static_cast<int>(target_imu_yaw_),
                                static_cast<int>(current_imu_yaw),
                                static_cast<int>(yaw_error),
                                static_cast<int>(target_speed),
                                static_cast<int>(current_yaw_speed),
                                static_cast<int>(output));
                        }
                        
                        MotorCommand cmd{static_cast<int16_t>(output)};
                        motor_cmd_[i]->publish(cmd);
                        continue;
                    }
                }
                
                if (config_.axis_configs[i].mode == Algorithms::AxisControlMode::VELOCITY) {
                    float yaw_speed_enc = yaw_delta_enc / dt;
                    axes_[i]->set_target_velocity(-yaw_speed_enc);
                } else {
                    float current_target = axes_[i]->get_target_position();
                    axes_[i]->set_target_position(current_target - yaw_delta_enc);
                }
            } else if (strcmp(axis_name, "pitch") == 0 || strcmp(axis_name, "pitch1") == 0) {
                if (config_.pitch_limit_enabled) {
                    float pitch_min_encoder = config_.pitch_min_angle * ER::Utils::Constants::DEG_TO_DJI_ENCODER;
                    float pitch_max_encoder = config_.pitch_max_angle * ER::Utils::Constants::DEG_TO_DJI_ENCODER;
                    
                    float current_target = axes_[i]->get_target_position();
                    float new_target = current_target + pitch_delta_enc;
                    
                    if (new_target < pitch_min_encoder) {
                        new_target = pitch_min_encoder;
                    } else if (new_target > pitch_max_encoder) {
                        new_target = pitch_max_encoder;
                    }
                    
                    axes_[i]->set_target_position(new_target);
                } else {
                    if (config_.pitch1_fixed_angle != 0.0f) {
                        float fixed_encoder = config_.pitch1_fixed_angle * ER::Utils::Constants::DEG_TO_DJI_ENCODER;
                        axes_[i]->set_target_position(fixed_encoder);
                    }
                }
            } else if (strcmp(axis_name, "pitch2") == 0) {
                float current_target = axes_[i]->get_target_position();
                axes_[i]->set_target_position(current_target - pitch_delta_enc);
            }
            
            float output = axes_[i]->update(state, dt);
            
            {
                static uint32_t debug_counter = 0;
                debug_counter++;
                if (debug_counter <= 10 || debug_counter % 500 == 0) {
                    float target_pos = axes_[i]->get_target_position();
                    float current_pos = state.position;
                    float error = target_pos - current_pos;
                    
                    int target_enc = static_cast<int>(target_pos);
                    int current_enc = static_cast<int>(current_pos);
                    int error_enc = static_cast<int>(error);
                    
                    int target_x10 = static_cast<int>(target_pos * 3600.0f / 8192.0f);
                    int current_x10 = static_cast<int>(current_pos * 3600.0f / 8192.0f);
                    int error_x10 = static_cast<int>(error * 3600.0f / 8192.0f);
                    
                    LOG_D("%s: target=%d.%d deg(%d) current=%d.%d deg(%d) error=%d.%d deg(%d) out=%d init=%d",
                        axis_name,
                        target_x10 / 10, target_x10 >= 0 ? (target_x10 % 10) : (-target_x10 % 10), target_enc,
                        current_x10 / 10, current_x10 >= 0 ? (current_x10 % 10) : (-current_x10 % 10), current_enc,
                        error_x10 / 10, error_x10 >= 0 ? (error_x10 % 10) : (-error_x10 % 10), error_enc,
                        static_cast<int>(output), axes_[i]->is_initialized() ? 1 : 0);
                }
            }
            
            MotorCommand cmd{static_cast<int16_t>(output)};
            motor_cmd_[i]->publish(cmd);
        }
    }

    void on_error(uint32_t code) override {
        LOG_E("Error: 0x%08X", code);
        stop_all_axes();
    }

    void on_stop() override {
        stop_all_axes();
        for (int i = 0; i < config_.axis_count; i++) {
            if (axes_[i]) {
                axes_[i]->reset();
            }
        }
    }

    bool on_resume() override {
        for (int i = 0; i < config_.axis_count; i++) {
            if (axes_[i]) {
                axes_[i]->reset();
                axes_[i]->set_initialized(false);
            }
        }
        return true;
    }

    Algorithms::GimbalAxis* get_axis(uint8_t index) {
        if (index < config_.axis_count) {
            return axes_[index];
        }
        return nullptr;
    }

    void set_axis_target(uint8_t index, float position) {
        if (index < config_.axis_count && axes_[index]) {
            axes_[index]->set_target_position(position);
        }
    }

private:
    void stop_all_axes() {
        for (int i = 0; i < config_.axis_count; i++) {
            if (motor_cmd_[i]) {
                MotorCommand cmd{0};
                motor_cmd_[i]->publish(cmd);
            }
        }
    }

    GimbalAxisContainerConfig config_;
    
    Algorithms::GimbalAxis* axes_[MAX_AXES];
    PIDController* pid_controllers_[MAX_AXES];
    FastTopic<MotorFeedback>* motor_fb_[MAX_AXES];
    FastTopic<MotorCommand>* motor_cmd_[MAX_AXES];
    FastTopic<RemoteData>* remote_topic_;
    FastTopic<IMUData>* imu_topic_;
    FastTopic<GimbalYawOffset>* yaw_offset_topic_;
    
    PIDController* imu_yaw_angle_pid_;
    PIDController* imu_yaw_speed_pid_;
    
    uint32_t last_update_time_;
    uint32_t last_remote_time_;
    
    float target_imu_yaw_;
    float last_imu_yaw_;
    bool imu_yaw_initialized_;
};

}
}
