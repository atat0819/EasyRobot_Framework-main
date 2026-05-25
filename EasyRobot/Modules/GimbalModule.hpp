#pragma once

#undef LOG_TAG
#define LOG_TAG "Gimbal"

#include "../Core/BaseModule.hpp"
#include "../Core/FastTopic.hpp"
#include "../Core/Types.hpp"
#include "../Core/DWT.hpp"
#include "../Core/EasyLog.hpp"
#include "topics.hpp"
#include "../Algorithms/IController.hpp"
#include "../Algorithms/IFeedforward.hpp"
#include "../Algorithms/PIDController.hpp"
#include "../Algorithms/Feedforward.hpp"
#include "../Common/Utils.hpp"

#include <cmath>
#include <cstdint>

extern "C" {
#include "EasyRobot_Plot.h"
}

namespace ER {
namespace Modules {

class GimbalModule : public BaseModule {
public:
    struct Config {
        PIDController::Config yaw_pid_config;
        PIDController::Config pitch_pid_config;
        PIDController::Config pitch2_pid_config;
        float friction_value = 500.0f;
        float gravity_k = 0.5f;
        float gravity_phi = 0.0f;
        TopicId yaw_fb_topic = TopicId::INVALID;
        TopicId yaw_cmd_topic = TopicId::INVALID;
        TopicId pitch_fb_topic = TopicId::INVALID;
        TopicId pitch_cmd_topic = TopicId::INVALID;
        TopicId pitch2_fb_topic = TopicId::INVALID;
        TopicId pitch2_cmd_topic = TopicId::INVALID;
        TopicId remote_topic = TopicId::INVALID;
        bool test_mode = false;
        float sin_amplitude = 4096.0f;
        float sin_period = 2.0f;
        float pitch1_fixed_angle = 73.23f;
        float max_yaw_speed = 100.0f;
        float max_pitch2_speed = 50.0f;
    };

    GimbalModule(const char* name, Frequency freq, const Config& cfg)
        : BaseModule(name, freq)
        , cfg_(cfg)
        , friction_ff_(cfg.friction_value)
        , gravity_ff_(cfg.gravity_k, cfg.gravity_phi)
        , yaw_fb_topic_(nullptr)
        , pitch_fb_topic_(nullptr)
        , pitch2_fb_topic_(nullptr)
        , yaw_cmd_topic_(nullptr)
        , pitch_cmd_topic_(nullptr)
        , pitch2_cmd_topic_(nullptr)
        , remote_topic_(nullptr)
        , yaw_target_(0.0f)
        , pitch_target_(0.0f)
        , pitch2_target_(0.0f)
        , last_update_time_(0)
        , test_start_time_(0)
        , yaw_center_(0)
        , pitch_center_(0)
        , pitch2_center_(0)
        , yaw_initialized_(false)
        , pitch_initialized_(false)
        , pitch2_initialized_(false)
    {
        yaw_pid_.set_config(cfg.yaw_pid_config);
        pitch_pid_.set_config(cfg.pitch_pid_config);
        pitch2_pid_.set_config(cfg.pitch2_pid_config);
        external_yaw_ctrl_ = nullptr;
        external_pitch_ctrl_ = nullptr;
    }

    void set_yaw_controller(Algorithms::IController* ctrl) {
        external_yaw_ctrl_ = ctrl;
    }

    void set_pitch_controller(Algorithms::IController* ctrl) {
        external_pitch_ctrl_ = ctrl;
    }

    void set_yaw_feedforward(Algorithms::IFeedforward* ff) {
        yaw_ff_ = ff;
    }

    void set_pitch_feedforward(Algorithms::IFeedforward* ff) {
        pitch_ff_ = ff;
    }

    void set_target(float yaw, float pitch) {
        yaw_target_ = yaw;
        pitch_target_ = pitch;
    }

    bool on_init() override {
        if (cfg_.yaw_fb_topic != TopicId::INVALID) {
            yaw_fb_topic_ = &get_topic<MotorFeedback>(cfg_.yaw_fb_topic);
            LOG_I("Yaw FB Topic: %s", get_topic_name(cfg_.yaw_fb_topic));
        }
        if (cfg_.yaw_cmd_topic != TopicId::INVALID) {
            yaw_cmd_topic_ = &get_topic<MotorCommand>(cfg_.yaw_cmd_topic);
            LOG_I("Yaw CMD Topic: %s", get_topic_name(cfg_.yaw_cmd_topic));
        }
        if (cfg_.pitch_fb_topic != TopicId::INVALID) {
            pitch_fb_topic_ = &get_topic<MotorFeedback>(cfg_.pitch_fb_topic);
            LOG_I("Pitch FB Topic: %s", get_topic_name(cfg_.pitch_fb_topic));
        }
        if (cfg_.pitch_cmd_topic != TopicId::INVALID) {
            pitch_cmd_topic_ = &get_topic<MotorCommand>(cfg_.pitch_cmd_topic);
            LOG_I("Pitch CMD Topic: %s", get_topic_name(cfg_.pitch_cmd_topic));
        }
        if (cfg_.pitch2_fb_topic != TopicId::INVALID) {
            pitch2_fb_topic_ = &get_topic<MotorFeedback>(cfg_.pitch2_fb_topic);
            LOG_I("Pitch2 FB Topic: %s", get_topic_name(cfg_.pitch2_fb_topic));
        }
        if (cfg_.pitch2_cmd_topic != TopicId::INVALID) {
            pitch2_cmd_topic_ = &get_topic<MotorCommand>(cfg_.pitch2_cmd_topic);
            LOG_I("Pitch2 CMD Topic: %s", get_topic_name(cfg_.pitch2_cmd_topic));
        }
        if (cfg_.remote_topic != TopicId::INVALID) {
            remote_topic_ = &get_topic<RemoteData>(cfg_.remote_topic);
            LOG_I("Remote Topic: %s", get_topic_name(cfg_.remote_topic));
        }

        // yaw_pid_.set_debug(true, 500, "PID_Yaw");
        // pitch_pid_.set_debug(true, 500, "PID_Pitch1");
        // pitch2_pid_.set_debug(true, 500, "PID_Pitch2");
        // LOG_D("PID Debug enabled (interval=500)");

        if (cfg_.test_mode) {
            LOG_W("TEST MODE: Sin wave, amp=%.0f, period=%.1fs",
                cfg_.sin_amplitude, cfg_.sin_period);
        }
        
        float pitch1_encoder = cfg_.pitch1_fixed_angle * ER::Utils::Constants::DEG_TO_DJI_ENCODER;
        LOG_I("Pitch1 fixed: %.2f deg (%.0f encoder)", 
                          cfg_.pitch1_fixed_angle, pitch1_encoder);
        LOG_I("Yaw/Pitch2 controlled by remote");

        LOG_I("Initialized");
        return true;
    }

    void on_update() override {
        ER_PIDParams_t pid_params;
        if (ER_PID_Receive(&pid_params)) {
            PIDController::Config config;
            config.kp = pid_params.kp;
            config.ki = pid_params.ki;
            config.kd = pid_params.kd;
            config.output_max = pid_params.output_max;
            config.output_min = -pid_params.output_max;
            config.integral_max = pid_params.integral_max;

            if (pid_params.motor_id == 0) {
                yaw_pid_.set_config(config);
                yaw_pid_.reset();
                LOG_D("[PID] Yaw params updated: Kp=%.2f, Ki=%.2f, Kd=%.2f",
                    config.kp, config.ki, config.kd);
            } else if (pid_params.motor_id == 1) {
                pitch_pid_.set_config(config);
                pitch_pid_.reset();
                LOG_D("[PID] Pitch params updated: Kp=%.2f, Ki=%.2f, Kd=%.2f",
                    config.kp, config.ki, config.kd);
            } else if (pid_params.motor_id == 2) {
                pitch2_pid_.set_config(config);
                pitch2_pid_.reset();
                LOG_D("[PID] Pitch2 params updated: Kp=%.2f, Ki=%.2f, Kd=%.2f",
                    config.kp, config.ki, config.kd);
            }
        }

        float dt = 0.001f;
        uint32_t now = DWTCounter::get_us();
        if (last_update_time_ != 0) {
            int32_t delta = static_cast<int32_t>(now - last_update_time_);
            if (delta < 0) {
                delta = static_cast<int32_t>(now);
            }
            dt = static_cast<float>(delta) * 1e-6f;
            if (dt <= 0.0f || dt > 0.01f) {
                dt = 0.001f;
            }
        }
        last_update_time_ = now;

        if (cfg_.test_mode) {
            update_test_mode(dt);
            return;
        }

        update_normal_mode(dt);
    }

    void on_error(uint32_t code) override {
        if (yaw_cmd_topic_) {
            MotorCommand cmd{0};
            yaw_cmd_topic_->publish(cmd);
        }
        if (pitch_cmd_topic_) {
            MotorCommand cmd{0};
            pitch_cmd_topic_->publish(cmd);
        }
        if (pitch2_cmd_topic_) {
            MotorCommand cmd{0};
            pitch2_cmd_topic_->publish(cmd);
        }
        LOG_E("Error 0x%08X", code);
    }

    void on_stop() override {
        if (yaw_cmd_topic_) {
            MotorCommand cmd{0};
            yaw_cmd_topic_->publish(cmd);
        }
        if (pitch_cmd_topic_) {
            MotorCommand cmd{0};
            pitch_cmd_topic_->publish(cmd);
        }
        if (pitch2_cmd_topic_) {
            MotorCommand cmd{0};
            pitch2_cmd_topic_->publish(cmd);
        }
        yaw_pid_.reset();
        pitch_pid_.reset();
        pitch2_pid_.reset();
    }

    bool on_resume() override {
        LOG_D("on_resume() called, resetting test_start_time_");
        yaw_pid_.reset();
        pitch_pid_.reset();
        pitch2_pid_.reset();
        yaw_initialized_ = false;
        pitch_initialized_ = false;
        pitch2_initialized_ = false;
        test_start_time_ = 0;
        return true;
    }

private:
    void update_test_mode(float dt) {
        float yaw_angle = 0.0f;
        float pitch_angle = 0.0f;
        float pitch2_angle = 0.0f;

        if (yaw_fb_topic_) {
            const MotorFeedback* fb = yaw_fb_topic_->subscribe();
            if (fb) {
                yaw_angle = static_cast<float>(fb->angle);
                if (!yaw_initialized_) {
                    yaw_center_ = yaw_angle;
                    yaw_initialized_ = true;
                    LOG_D("Yaw center: %.0f", yaw_center_);
                }
            }
        }

        if (pitch_fb_topic_) {
            const MotorFeedback* fb = pitch_fb_topic_->subscribe();
            if (fb) {
                pitch_angle = static_cast<float>(fb->angle);
                if (!pitch_initialized_) {
                    pitch_center_ = pitch_angle;
                    pitch_initialized_ = true;
                    LOG_D("Pitch center: %.0f", pitch_center_);
                }
            }
        }

        if (pitch2_fb_topic_) {
            const MotorFeedback* fb = pitch2_fb_topic_->subscribe();
            if (fb) {
                pitch2_angle = static_cast<float>(fb->angle);
                if (!pitch2_initialized_) {
                    pitch2_center_ = pitch2_angle;
                    pitch2_initialized_ = true;
                    LOG_D("Pitch2 center: %.0f", pitch2_center_);
                }
            }
        }

        bool yaw_ready = (yaw_fb_topic_ == nullptr) || yaw_initialized_;
        bool pitch_ready = (pitch_fb_topic_ == nullptr) || pitch_initialized_;
        bool pitch2_ready = (pitch2_fb_topic_ == nullptr) || pitch2_initialized_;

        if (!yaw_ready || !pitch_ready || !pitch2_ready) {
            return;
        }

        uint32_t now = HAL_GetTick();
        if (test_start_time_ == 0 && now > 0) {
            test_start_time_ = now;
            LOG_D("Test started at %u", test_start_time_);
        }

        if (test_start_time_ == 0) {
            return;
        }

        float elapsed = static_cast<float>(now - test_start_time_) / 1000.0f;
        float sin_value = sinf(2.0f * 3.14159265f * elapsed / cfg_.sin_period);

        float yaw_target = yaw_center_ + cfg_.sin_amplitude * sin_value;
        float pitch_target = pitch_center_ + cfg_.sin_amplitude * sin_value;
        float pitch2_target = pitch2_center_ + cfg_.sin_amplitude * sin_value;

        float yaw_output = compute_angle_pid(yaw_pid_, yaw_target, yaw_angle, dt);
        float pitch_output = compute_angle_pid(pitch_pid_, pitch_target, pitch_angle, dt);
        float pitch2_output = compute_angle_pid(pitch2_pid_, pitch2_target, pitch2_angle, dt);

        if (yaw_cmd_topic_) {
            MotorCommand cmd{static_cast<int16_t>(yaw_output)};
            yaw_cmd_topic_->publish(cmd);
        }

        if (pitch_cmd_topic_) {
            MotorCommand cmd{static_cast<int16_t>(pitch_output)};
            pitch_cmd_topic_->publish(cmd);
        }

        if (pitch2_cmd_topic_) {
            MotorCommand cmd{static_cast<int16_t>(pitch2_output)};
            pitch2_cmd_topic_->publish(cmd);
        }

        ER_Plot_Send(yaw_target, yaw_angle, pitch_target, pitch_angle, yaw_output, pitch_output);
    }

    void update_normal_mode(float dt) {
        uint32_t current_time = HAL_GetTick();

        bool emergency_stop = false;
        if (remote_topic_) {
            const RemoteData* remote = remote_topic_->subscribe();
            if (remote && (current_time - remote->timestamp < ER::Utils::Constants::DEFAULT_REMOTE_TIMEOUT_MS)) {
                if (remote->s1 == 2 && remote->s2 == 2) {
                    emergency_stop = true;
                }
                float yaw_speed_encoder = cfg_.max_yaw_speed * ER::Utils::Constants::DEG_TO_DJI_ENCODER;
                float pitch2_speed_encoder = cfg_.max_pitch2_speed * ER::Utils::Constants::DEG_TO_DJI_ENCODER;
                float yaw_delta = -remote->right_x * yaw_speed_encoder * dt;
                float pitch2_delta = remote->right_y * pitch2_speed_encoder * dt;
                yaw_target_ += yaw_delta;
                pitch2_target_ += pitch2_delta;
                
                remote_log_counter_++;
                if (remote_log_counter_ >= 1000) {
                    remote_log_counter_ = 0;
                    int rx_int = static_cast<int>(remote->right_x * 100);
                    int ry_int = static_cast<int>(remote->right_y * 100);
                    int yaw_delta_int = static_cast<int>(yaw_delta * 100);
                    int pitch2_delta_int = static_cast<int>(pitch2_delta * 100);
                    LOG_D("[Gimbal] RX: %d.%02d | RY: %d.%02d | "
                                         "YawDelta: %d.%02d | Pitch2Delta: %d.%02d",
                                      rx_int / 100, (rx_int < 0 ? -rx_int : rx_int) % 100,
                                      ry_int / 100, (ry_int < 0 ? -ry_int : ry_int) % 100,
                                      yaw_delta_int / 100, (yaw_delta_int < 0 ? -yaw_delta_int : yaw_delta_int) % 100,
                                      pitch2_delta_int / 100, (pitch2_delta_int < 0 ? -pitch2_delta_int : pitch2_delta_int) % 100);
                }
            }
        }

        if (emergency_stop) {
            if (yaw_cmd_topic_) {
                MotorCommand cmd{0};
                yaw_cmd_topic_->publish(cmd);
            }
            if (pitch_cmd_topic_) {
                MotorCommand cmd{0};
                pitch_cmd_topic_->publish(cmd);
            }
            if (pitch2_cmd_topic_) {
                MotorCommand cmd{0};
                pitch2_cmd_topic_->publish(cmd);
            }
            return;
        }

        float yaw_angle = 0.0f;
        bool yaw_online = false;
        if (yaw_fb_topic_) {
            const MotorFeedback* fb = yaw_fb_topic_->subscribe();
            if (fb) {
                if (current_time - fb->timestamp > ER::Utils::Constants::DEFAULT_MOTOR_TIMEOUT_MS) {
                    if (yaw_cmd_topic_) {
                        MotorCommand cmd{0};
                        yaw_cmd_topic_->publish(cmd);
                    }
                    return;
                }
                yaw_angle = static_cast<float>(fb->angle);
                yaw_online = true;
                if (!yaw_initialized_) {
                    yaw_target_ = yaw_angle;
                    yaw_initialized_ = true;
                    LOG_D("[Gimbal] Yaw initialized to %.0f encoder", yaw_target_);
                }
            }
        }

        float pitch_angle = 0.0f;
        bool pitch_online = false;
        if (pitch_fb_topic_) {
            const MotorFeedback* fb = pitch_fb_topic_->subscribe();
            if (fb) {
                if (current_time - fb->timestamp > ER::Utils::Constants::DEFAULT_MOTOR_TIMEOUT_MS) {
                    if (pitch_cmd_topic_) {
                        MotorCommand cmd{0};
                        pitch_cmd_topic_->publish(cmd);
                    }
                    return;
                }
                pitch_angle = static_cast<float>(fb->angle);
                pitch_online = true;
            }
        }

        float pitch2_angle = 0.0f;
        bool pitch2_online = false;
        if (pitch2_fb_topic_) {
            const MotorFeedback* fb = pitch2_fb_topic_->subscribe();
            if (fb) {
                if (current_time - fb->timestamp > ER::Utils::Constants::DEFAULT_MOTOR_TIMEOUT_MS) {
                    if (pitch2_cmd_topic_) {
                        MotorCommand cmd{0};
                        pitch2_cmd_topic_->publish(cmd);
                    }
                    return;
                }
                pitch2_angle = static_cast<float>(fb->angle);
                pitch2_online = true;
                if (!pitch2_initialized_) {
                    pitch2_target_ = pitch2_angle;
                    pitch2_initialized_ = true;
                    LOG_D("[Gimbal] Pitch2 initialized to %.0f encoder", pitch2_target_);
                }
            }
        }

        float pitch1_fixed_encoder = cfg_.pitch1_fixed_angle * ER::Utils::Constants::DEG_TO_DJI_ENCODER;

        float yaw_output = 0.0f;
        if (yaw_online || yaw_fb_topic_ == nullptr) {
            yaw_output = compute_angle_pid(yaw_pid_, yaw_target_, yaw_angle, dt);
        }

        float pitch_output = 0.0f;
        if (pitch_online || pitch_fb_topic_ == nullptr) {
            pitch_output = compute_angle_pid(pitch_pid_, pitch1_fixed_encoder, pitch_angle, dt);
        }

        float pitch2_output = 0.0f;
        if (pitch2_online || pitch2_fb_topic_ == nullptr) {
            pitch2_output = compute_angle_pid(pitch2_pid_, pitch2_target_, pitch2_angle, dt);
        }

        if (yaw_ff_) {
            yaw_output += yaw_ff_->compute(yaw_target_);
        } else {
            friction_ff_.compute(yaw_target_);
            gravity_ff_.compute(yaw_target_);
            yaw_output += friction_ff_.getFeedforward() + gravity_ff_.getFeedforward();
        }

        if (yaw_cmd_topic_) {
            MotorCommand cmd{static_cast<int16_t>(yaw_output)};
            yaw_cmd_topic_->publish(cmd);
        }

        if (pitch_cmd_topic_) {
            MotorCommand cmd{static_cast<int16_t>(pitch_output)};
            pitch_cmd_topic_->publish(cmd);
        }

        if (pitch2_cmd_topic_) {
            MotorCommand cmd{static_cast<int16_t>(pitch2_output)};
            pitch2_cmd_topic_->publish(cmd);
        }
    }

    float compute_angle_pid(PIDController& pid, float target, float current, float dt) {
        float error = ER::Utils::normalize_dji_encoder_error(target - current);

        pid.set_target(current + error);
        return pid.update(current, dt);
    }

    Config cfg_;
    PIDController yaw_pid_;
    PIDController pitch_pid_;
    PIDController pitch2_pid_;
    Algorithms::FrictionFeedforward friction_ff_;
    Algorithms::GravityFeedforward gravity_ff_;

    Algorithms::IController* external_yaw_ctrl_;
    Algorithms::IController* external_pitch_ctrl_;
    Algorithms::IFeedforward* yaw_ff_ = nullptr;
    Algorithms::IFeedforward* pitch_ff_ = nullptr;

    FastTopic<MotorFeedback>* yaw_fb_topic_;
    FastTopic<MotorFeedback>* pitch_fb_topic_;
    FastTopic<MotorFeedback>* pitch2_fb_topic_;
    FastTopic<MotorCommand>* yaw_cmd_topic_;
    FastTopic<MotorCommand>* pitch_cmd_topic_;
    FastTopic<MotorCommand>* pitch2_cmd_topic_;
    FastTopic<RemoteData>* remote_topic_;

    float yaw_target_;
    float pitch_target_;
    float pitch2_target_;
    uint32_t last_update_time_;

    uint32_t test_start_time_;
    float yaw_center_;
    float pitch_center_;
    float pitch2_center_;
    bool yaw_initialized_;
    bool pitch_initialized_;
    bool pitch2_initialized_;
    
    uint32_t remote_log_counter_{0};
};

}
}
