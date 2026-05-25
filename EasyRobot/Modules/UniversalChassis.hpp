#pragma once

#undef LOG_TAG
#define LOG_TAG "Chassis"

#include "../Core/BaseModule.hpp"
#include "../Core/FastTopic.hpp"
#include "../Core/Types.hpp"
#include "../Core/EasyLog.hpp"
#include "topics.hpp"
#include "../Algorithms/IKinematicsSolver.hpp"
#include "../Algorithms/KinematicsSolvers.hpp"
#include "../Algorithms/PIDController.hpp"
#include "../Algorithms/ChassisBehavior.hpp"
#include "../Common/Utils.hpp"
#include "../Core/FrameworkConfig.hpp"
#include <cstdint>
#include <cstring>

extern "C" {
#include "stm32f4xx_hal.h"
}

namespace ER {
namespace Modules {

struct UniversalChassisConfig {
    uint8_t wheel_count = 4;
    float max_vx = 6.0f;
    float max_vy = 6.0f;
    float max_vw = 10.0f;
    
    char solver_type[16] = "omni";
    
    Algorithms::OmniSolver::Config omni_config;
    Algorithms::MecanumSolver::Config mecanum_config;
    Algorithms::DifferentialSolver::Config differential_config;
    Algorithms::StringWheelSolver::Config string_wheel_config;
    
    PIDController::Config pid_config[4];
    PIDController::Config steer_pid_config[4];
    
    TopicId motor_fb_topics[4] = {
        TopicId::INVALID, TopicId::INVALID, TopicId::INVALID, TopicId::INVALID
    };
    TopicId motor_cmd_topics[4] = {
        TopicId::INVALID, TopicId::INVALID, TopicId::INVALID, TopicId::INVALID
    };
    TopicId steer_fb_topics[4] = {
        TopicId::INVALID, TopicId::INVALID, TopicId::INVALID, TopicId::INVALID
    };
    TopicId steer_cmd_topics[4] = {
        TopicId::INVALID, TopicId::INVALID, TopicId::INVALID, TopicId::INVALID
    };
    TopicId chassis_cmd_topic = TopicId::INVALID;
    
    bool has_steer_motors = false;
};

class UniversalChassis : public BaseModule {
public:
    static constexpr uint8_t MAX_WHEELS = ER_CHASSIS_MAX_WHEELS;

    UniversalChassis(const char* name, Frequency freq, 
                     const UniversalChassisConfig& config)
        : BaseModule(name, freq)
        , config_(config)
        , chassis_cmd_topic_(nullptr)
        , last_update_time_(0)
        , solver_(nullptr)
        , string_solver_(nullptr)
    {
        for (int i = 0; i < MAX_WHEELS; i++) {
            pid_[i].set_config(config.pid_config[i]);
            steer_pid_[i].set_config(config.steer_pid_config[i]);
            motor_fb_[i] = nullptr;
            motor_cmd_[i] = nullptr;
            steer_fb_[i] = nullptr;
            steer_cmd_[i] = nullptr;
        }
        
        create_solver();
    }

    ~UniversalChassis() {
        if (solver_) {
            delete solver_;
            solver_ = nullptr;
        }
        string_solver_ = nullptr;
    }

    UniversalChassis(UniversalChassis&& other) noexcept
        : BaseModule(std::move(other))
        , config_(other.config_)
        , chassis_cmd_topic_(other.chassis_cmd_topic_)
        , last_update_time_(other.last_update_time_)
        , solver_(other.solver_)
        , string_solver_(other.string_solver_)
    {
        for (int i = 0; i < MAX_WHEELS; i++) {
            pid_[i] = other.pid_[i];
            steer_pid_[i] = other.steer_pid_[i];
            motor_fb_[i] = other.motor_fb_[i];
            motor_cmd_[i] = other.motor_cmd_[i];
            steer_fb_[i] = other.steer_fb_[i];
            steer_cmd_[i] = other.steer_cmd_[i];
        }
        other.solver_ = nullptr;
        other.string_solver_ = nullptr;
        other.chassis_cmd_topic_ = nullptr;
        for (int i = 0; i < MAX_WHEELS; i++) {
            other.motor_fb_[i] = nullptr;
            other.motor_cmd_[i] = nullptr;
            other.steer_fb_[i] = nullptr;
            other.steer_cmd_[i] = nullptr;
        }
    }

    UniversalChassis& operator=(UniversalChassis&& other) noexcept {
        if (this != &other) {
            BaseModule::operator=(std::move(other));
            config_ = other.config_;
            chassis_cmd_topic_ = other.chassis_cmd_topic_;
            last_update_time_ = other.last_update_time_;
            
            delete solver_;
            solver_ = other.solver_;
            string_solver_ = other.string_solver_;
            
            for (int i = 0; i < MAX_WHEELS; i++) {
                pid_[i] = other.pid_[i];
                steer_pid_[i] = other.steer_pid_[i];
                motor_fb_[i] = other.motor_fb_[i];
                motor_cmd_[i] = other.motor_cmd_[i];
                steer_fb_[i] = other.steer_fb_[i];
                steer_cmd_[i] = other.steer_cmd_[i];
            }
            
            other.solver_ = nullptr;
            other.string_solver_ = nullptr;
            other.chassis_cmd_topic_ = nullptr;
            for (int i = 0; i < MAX_WHEELS; i++) {
                other.motor_fb_[i] = nullptr;
                other.motor_cmd_[i] = nullptr;
                other.steer_fb_[i] = nullptr;
                other.steer_cmd_[i] = nullptr;
            }
        }
        return *this;
    }

    UniversalChassis(const UniversalChassis&) = delete;
    UniversalChassis& operator=(const UniversalChassis&) = delete;

    bool on_init() override {
        if (!solver_) {
            LOG_E("No kinematics solver!");
            return false;
        }
        
        LOG_I("Using solver: %s", solver_->get_solver_name());
        
        for (int i = 0; i < config_.wheel_count; i++) {
            if (config_.motor_fb_topics[i] != TopicId::INVALID) {
                motor_fb_[i] = &get_topic<MotorFeedback>(config_.motor_fb_topics[i]);
                LOG_I("Motor[%d] FB Topic: %s", i, get_topic_name(config_.motor_fb_topics[i]));
            }
            if (config_.motor_cmd_topics[i] != TopicId::INVALID) {
                motor_cmd_[i] = &get_topic<MotorCommand>(config_.motor_cmd_topics[i]);
                LOG_I("Motor[%d] CMD Topic: %s", i, get_topic_name(config_.motor_cmd_topics[i]));
            }
            
            if (config_.has_steer_motors) {
                if (config_.steer_fb_topics[i] != TopicId::INVALID) {
                    steer_fb_[i] = &get_topic<MotorFeedback>(config_.steer_fb_topics[i]);
                    LOG_I("Steer[%d] FB Topic: %s", i, get_topic_name(config_.steer_fb_topics[i]));
                }
                if (config_.steer_cmd_topics[i] != TopicId::INVALID) {
                    steer_cmd_[i] = &get_topic<MotorCommand>(config_.steer_cmd_topics[i]);
                    LOG_I("Steer[%d] CMD Topic: %s", i, get_topic_name(config_.steer_cmd_topics[i]));
                }
            }
        }
        
        if (config_.chassis_cmd_topic != TopicId::INVALID) {
            chassis_cmd_topic_ = &get_topic<Algorithms::ChassisVelocityCmd>(
                config_.chassis_cmd_topic);
            LOG_I("Chassis CMD Topic: %s", get_topic_name(config_.chassis_cmd_topic));
        }
        
        LOG_I("Initialized with %d wheels, steer_motors: %d", 
            config_.wheel_count, config_.has_steer_motors ? 1 : 0);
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
        
        if (!chassis_cmd_topic_) {
            static bool log_once = false;
            if (!log_once) {
                LOG_E("chassis_cmd_topic_ is NULL!");
                log_once = true;
            }
            return;
        }
        
        const Algorithms::ChassisVelocityCmd* cmd = chassis_cmd_topic_->subscribe();
        if (!cmd) {
            static uint32_t no_cmd_counter = 0;
            no_cmd_counter++;
            if (no_cmd_counter <= 5 || no_cmd_counter % 500 == 0) {
                LOG_W("No chassis command received!");
            }
            stop_all_motors();
            return;
        }
        
        uint32_t cmd_age = now - cmd->timestamp;
        if (cmd_age > 100) {
            static uint32_t timeout_counter = 0;
            timeout_counter++;
            if (timeout_counter <= 5 || timeout_counter % 500 == 0) {
                LOG_W("CMD timeout! age=%dms", cmd_age);
            }
            stop_all_motors();
            return;
        }
        
        Algorithms::WheelOutput wheel_out[MAX_WHEELS];
        solver_->inverse_kinematics(cmd->vx, cmd->vy, cmd->vw, wheel_out);
        
        if (cmd->emergency_stop) {
            for (int i = 0; i < config_.wheel_count; i++) {
                if (motor_cmd_[i]) {
                    MotorCommand zero_cmd{0};
                    motor_cmd_[i]->publish(zero_cmd);
                }
                pid_[i].reset();
            }
            static uint32_t estop_log_counter = 0;
            estop_log_counter++;
            if (estop_log_counter >= 500) {
                estop_log_counter = 0;
                LOG_E("EMERGENCY STOP - Motors output 0");
            }
            return;
        }
        
        static uint32_t debug_counter = 0;
        debug_counter++;
        if (debug_counter >= 500) {
            debug_counter = 0;
            // LOG_D("Vx:%d Vy:%d Vw:%d | W0:%d W1:%d W2:%d W3:%d",
            //     static_cast<int>(cmd->vx * 100),
            //     static_cast<int>(cmd->vy * 100),
            //     static_cast<int>(cmd->vw * 100),
            //     static_cast<int>(wheel_out[0].speed),
            //     static_cast<int>(wheel_out[1].speed),
            //     static_cast<int>(wheel_out[2].speed),
            //     static_cast<int>(wheel_out[3].speed));
        }
        
        for (int i = 0; i < config_.wheel_count; i++) {
            if (!motor_fb_[i] || !motor_cmd_[i]) continue;
            
            const MotorFeedback* fb = motor_fb_[i]->subscribe();
            if (!fb || (now - fb->timestamp > ER::Utils::Constants::DEFAULT_MOTOR_TIMEOUT_MS)) {
                MotorCommand zero_cmd{0};
                motor_cmd_[i]->publish(zero_cmd);
                continue;
            }
            
            float current_speed = static_cast<float>(fb->speed);
            float target_speed = wheel_out[i].speed;
            
            pid_[i].set_target(target_speed);
            float output = pid_[i].update(current_speed, dt);
            
            int16_t final_output = static_cast<int16_t>(output);
            
            static uint32_t pid_log_counter = 0;
            pid_log_counter++;
            if (pid_log_counter >= 200) {
                pid_log_counter = 0;
                LOG_D("[PID%d] Tgt:%d Cur:%d Out:%d",
                    i,
                    static_cast<int>(target_speed),
                    static_cast<int>(current_speed),
                    static_cast<int>(final_output));
            }
            
            MotorCommand motor_cmd{final_output};
            motor_cmd_[i]->publish(motor_cmd);
            
            if (config_.has_steer_motors && steer_fb_[i] && steer_cmd_[i]) {
                const MotorFeedback* steer_fb_data = steer_fb_[i]->subscribe();
                if (steer_fb_data && (now - steer_fb_data->timestamp <= 100)) {
                    float current_angle = static_cast<float>(steer_fb_data->angle);
                    float target_angle = wheel_out[i].angle;
                    
                    steer_pid_[i].set_target(target_angle);
                    float steer_output = steer_pid_[i].update(current_angle, dt);
                    
                    int16_t steer_final_output = static_cast<int16_t>(steer_output);
                    
                    MotorCommand steer_cmd{steer_final_output};
                    steer_cmd_[i]->publish(steer_cmd);
                    
                    if (string_solver_) {
                        float angles[4];
                        for (int j = 0; j < 4; j++) {
                            const MotorFeedback* sfb = steer_fb_[j] ? steer_fb_[j]->subscribe() : nullptr;
                            angles[j] = sfb ? static_cast<float>(sfb->angle) : 0.0f;
                        }
                        string_solver_->update_steer_angles(angles);
                    }
                }
            }
        }
    }

    void on_error(uint32_t code) override {
        LOG_E("Error: 0x%08X", code);
        stop_all_motors();
    }

    void on_stop() override {
        stop_all_motors();
        for (int i = 0; i < config_.wheel_count; i++) {
            pid_[i].reset();
            if (config_.has_steer_motors) {
                steer_pid_[i].reset();
            }
        }
    }

    bool on_resume() override {
        for (int i = 0; i < config_.wheel_count; i++) {
            pid_[i].reset();
            if (config_.has_steer_motors) {
                steer_pid_[i].reset();
            }
        }
        return true;
    }

private:
    void create_solver() {
        if (strcmp(config_.solver_type, "omni") == 0 ||
            strcmp(config_.solver_type, "OmniSolver") == 0) {
            solver_ = new Algorithms::OmniSolver(config_.omni_config);
        } else if (strcmp(config_.solver_type, "mecanum") == 0 ||
                   strcmp(config_.solver_type, "MecanumSolver") == 0) {
            solver_ = new Algorithms::MecanumSolver(config_.mecanum_config);
        } else if (strcmp(config_.solver_type, "differential") == 0 ||
                   strcmp(config_.solver_type, "DifferentialSolver") == 0) {
            solver_ = new Algorithms::DifferentialSolver(config_.differential_config);
        } else if (strcmp(config_.solver_type, "string_wheel") == 0 ||
                   strcmp(config_.solver_type, "StringWheelSolver") == 0) {
            string_solver_ = new Algorithms::StringWheelSolver(config_.string_wheel_config);
            solver_ = string_solver_;
        } else {
            solver_ = new Algorithms::OmniSolver(config_.omni_config);
        }
    }

    void stop_all_motors() {
        for (int i = 0; i < config_.wheel_count; i++) {
            if (motor_cmd_[i]) {
                MotorCommand cmd{0};
                motor_cmd_[i]->publish(cmd);
            }
            if (config_.has_steer_motors && steer_cmd_[i]) {
                MotorCommand cmd{0};
                steer_cmd_[i]->publish(cmd);
            }
        }
    }

    UniversalChassisConfig config_;
    Algorithms::IKinematicsSolver* solver_;
    Algorithms::StringWheelSolver* string_solver_;
    
    PIDController pid_[MAX_WHEELS];
    PIDController steer_pid_[MAX_WHEELS];
    FastTopic<MotorFeedback>* motor_fb_[MAX_WHEELS];
    FastTopic<MotorCommand>* motor_cmd_[MAX_WHEELS];
    FastTopic<MotorFeedback>* steer_fb_[MAX_WHEELS];
    FastTopic<MotorCommand>* steer_cmd_[MAX_WHEELS];
    FastTopic<Algorithms::ChassisVelocityCmd>* chassis_cmd_topic_;
    
    uint32_t last_update_time_;
};

}
}
