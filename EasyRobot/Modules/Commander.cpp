#undef LOG_TAG
#define LOG_TAG "Commander"

#include "Commander.hpp"
#include "../Core/DWT.hpp"
#include "../Core/EasyLog.hpp"
#include <string>

extern "C" {
#include "stm32f4xx_hal.h"
}

namespace ER {
namespace Modules {

Commander::Commander(const char* name, Frequency freq, const CommanderConfig& config)
    : BaseModule(name, freq)
    , config_(config)
    , current_behavior_(nullptr)
    , current_mode_name_(config.default_mode)
    , last_update_time_(0)
    , speed_multiplier_(1.0f)
    , is_emergency_stop_(false)
    , yaw_offset_valid_(false)
    , gimbal_yaw_angle_(0.0f)
    , log_counter_(0)
{
}

Commander::~Commander() {
}

Commander::Commander(Commander&& other) noexcept
    : BaseModule(std::move(other))
    , config_(other.config_)
    , behavior_registry_(std::move(other.behavior_registry_))
    , current_behavior_(other.current_behavior_)
    , current_mode_name_(std::move(other.current_mode_name_))
    , remote_topic_(other.remote_topic_)
    , imu_topic_(other.imu_topic_)
    , yaw_offset_topic_(other.yaw_offset_topic_)
    , chassis_cmd_topic_(other.chassis_cmd_topic_)
    , gimbal_cmd_topic_(other.gimbal_cmd_topic_)
    , last_update_time_(other.last_update_time_)
    , speed_multiplier_(other.speed_multiplier_)
    , is_emergency_stop_(other.is_emergency_stop_)
    , yaw_offset_valid_(other.yaw_offset_valid_)
    , gimbal_yaw_angle_(other.gimbal_yaw_angle_)
    , behavior_ctx_(other.behavior_ctx_)
    , log_counter_(other.log_counter_)
{
    other.current_behavior_ = nullptr;
    other.remote_topic_ = nullptr;
    other.imu_topic_ = nullptr;
    other.yaw_offset_topic_ = nullptr;
    other.chassis_cmd_topic_ = nullptr;
    other.gimbal_cmd_topic_ = nullptr;
}

Commander& Commander::operator=(Commander&& other) noexcept {
    if (this != &other) {
        BaseModule::operator=(std::move(other));
        config_ = other.config_;
        behavior_registry_ = std::move(other.behavior_registry_);
        current_behavior_ = other.current_behavior_;
        current_mode_name_ = std::move(other.current_mode_name_);
        remote_topic_ = other.remote_topic_;
        imu_topic_ = other.imu_topic_;
        yaw_offset_topic_ = other.yaw_offset_topic_;
        chassis_cmd_topic_ = other.chassis_cmd_topic_;
        gimbal_cmd_topic_ = other.gimbal_cmd_topic_;
        last_update_time_ = other.last_update_time_;
        speed_multiplier_ = other.speed_multiplier_;
        is_emergency_stop_ = other.is_emergency_stop_;
        yaw_offset_valid_ = other.yaw_offset_valid_;
        gimbal_yaw_angle_ = other.gimbal_yaw_angle_;
        behavior_ctx_ = other.behavior_ctx_;
        log_counter_ = other.log_counter_;
        
        other.current_behavior_ = nullptr;
        other.remote_topic_ = nullptr;
        other.imu_topic_ = nullptr;
        other.yaw_offset_topic_ = nullptr;
        other.chassis_cmd_topic_ = nullptr;
        other.gimbal_cmd_topic_ = nullptr;
    }
    return *this;
}

bool Commander::on_init() {
    if (config_.remote_topic != TopicId::INVALID) {
        remote_topic_ = &get_topic<RemoteData>(config_.remote_topic);
        LOG_I("Remote Topic: %s", get_topic_name(config_.remote_topic));
    }
    
    if (config_.imu_topic != TopicId::INVALID) {
        imu_topic_ = &get_topic<IMUData>(config_.imu_topic);
        LOG_I("IMU Topic: %s", get_topic_name(config_.imu_topic));
    }
    
    if (config_.yaw_offset_topic != TopicId::INVALID) {
        yaw_offset_topic_ = &get_topic<GimbalYawOffset>(config_.yaw_offset_topic);
        LOG_I("YawOffset Topic: %s", get_topic_name(config_.yaw_offset_topic));
    }
    
    if (config_.chassis_cmd_topic != TopicId::INVALID) {
        chassis_cmd_topic_ = &get_topic<Algorithms::ChassisVelocityCmd>(
            config_.chassis_cmd_topic);
        LOG_I("Chassis CMD Topic: %s", get_topic_name(config_.chassis_cmd_topic));
    }
    
    if (config_.gimbal_cmd_topic != TopicId::INVALID) {
        gimbal_cmd_topic_ = &get_topic<Algorithms::GimbalAngleCmd>(
            config_.gimbal_cmd_topic);
        LOG_I("Gimbal CMD Topic: %s", get_topic_name(config_.gimbal_cmd_topic));
    }
    
    if (current_behavior_) {
        current_behavior_->on_enter();
    }
    
    LOG_I("Initialized with mode: %s", current_mode_name_.c_str());
    
    return true;
}

void Commander::on_update() {
    uint32_t now = HAL_GetTick();
    float dt = 0.001f;
    if (last_update_time_ != 0) {
        dt = static_cast<float>(now - last_update_time_) * 0.001f;
        if (dt <= 0.0f || dt > 0.1f) dt = 0.001f;
    }
    last_update_time_ = now;
    
    update_from_remote();
    
    if (!remote_topic_) {
        return;
    }
    
    const RemoteData* remote = remote_topic_->subscribe();
    if (!remote || (now - remote->timestamp > ER::Utils::Constants::DEFAULT_REMOTE_TIMEOUT_MS)) {
        publish_zero_velocity();
        return;
    }
    
    InputMapper::instance().update_from_remote(*remote);
    InputMapper::instance().dispatch_all();
    
    if (is_emergency_stop_) {
        publish_zero_velocity();
        return;
    }
    
    if (!yaw_offset_valid_ && yaw_offset_topic_) {
        publish_zero_velocity();
        return;
    }
    
    behavior_ctx_.vx_remote = apply_deadzone(remote->right_y) * speed_multiplier_;
    behavior_ctx_.vy_remote = apply_deadzone(remote->right_x) * speed_multiplier_;
    behavior_ctx_.vw_remote = 0.0f;
    behavior_ctx_.gimbal_yaw_angle = gimbal_yaw_angle_;
    behavior_ctx_.dt = dt;
    behavior_ctx_.remote = remote;
    
    if (current_behavior_) {
        auto cmd = current_behavior_->compute(behavior_ctx_);
        cmd.timestamp = now;
        publish_velocity_command(cmd);
    }
    
    log_counter_++;
    if (log_counter_ >= 500) {
        log_counter_ = 0;
        int vx_int = static_cast<int>(behavior_ctx_.vx_remote * 100);
        int vy_int = static_cast<int>(behavior_ctx_.vy_remote * 100);
        LOG_D("Mode:%s | Vx:%d.%02d Vy:%d.%02d",
            current_mode_name_.c_str(),
            vx_int / 100, abs(vx_int) % 100,
            vy_int / 100, abs(vy_int) % 100);
    }
}

void Commander::on_error(uint32_t code) {
    LOG_E("Error: 0x%08X", code);
    publish_zero_velocity();
}

void Commander::on_stop() {
    publish_zero_velocity();
}

bool Commander::on_resume() {
    is_emergency_stop_ = false;
    speed_multiplier_ = 1.0f;
    last_update_time_ = 0;
    
    if (current_behavior_) {
        current_behavior_->on_enter();
    }
    
    LOG_I("Resumed with mode: %s", current_mode_name_.c_str());
    return true;
}

void Commander::register_behavior(const char* mode_name, Algorithms::IChassisBehavior* behavior) {
    if (!mode_name || !behavior) return;
    
    behavior_registry_[std::string(mode_name)] = behavior;
    LOG_I("Registered behavior: %s", mode_name);
    
    if (current_mode_name_ == mode_name) {
        current_behavior_ = behavior;
    }
}

bool Commander::switch_mode(const char* mode_name) {
    if (!mode_name) return false;
    
    std::string target_mode(mode_name);
    auto it = behavior_registry_.find(target_mode);
    if (it == behavior_registry_.end()) {
        LOG_E("Unknown mode: %s", mode_name);
        return false;
    }
    
    if (current_mode_name_ == target_mode) {
        return true;
    }
    
    if (current_behavior_) {
        current_behavior_->on_exit();
    }
    
    current_mode_name_ = target_mode;
    current_behavior_ = it->second;
    
    if (target_mode != "STOP") {
        is_emergency_stop_ = false;
    }
    
    if (current_behavior_) {
        current_behavior_->on_enter();
    }
    
    LOG_I("Switched to mode: %s", mode_name);
    return true;
}

const char* Commander::get_current_mode() const {
    return current_mode_name_.c_str();
}

void Commander::bind_input_actions() {
    auto& mapper = InputMapper::instance();
    
    mapper.bind_rc_switch(1, 1, KeyState::PRESSED_DOWN, [this]() {
        switch_mode("SPIN");
    }, "SwitchToSpin");
    
    mapper.bind_rc_switch(1, 2, KeyState::PRESSED_DOWN, [this]() {
        switch_mode("FREE");
    }, "SwitchToFree");
    
    mapper.bind_rc_switch(1, 3, KeyState::PRESSED_DOWN, [this]() {
        switch_mode("FOLLOW");
    }, "SwitchToFollow");
    
    mapper.bind_rc_switch(1, 0, KeyState::PRESSED_DOWN, [this]() {
        is_emergency_stop_ = true;
        switch_mode("STOP");
    }, "EmergencyStop");
    
    mapper.bind_rc_switch(1, 2, KeyState::PRESSED_DOWN, [this]() {
        is_emergency_stop_ = true;
        switch_mode("STOP");
    }, "EmergencyStopS1Mid");
    
    LOG_I("Input actions bound");
}

void Commander::set_speed_multiplier(float multiplier) {
    speed_multiplier_ = multiplier;
}

void Commander::update_from_remote() {
    uint32_t now = HAL_GetTick();
    
    if (yaw_offset_topic_) {
        const GimbalYawOffset* yaw_offset = yaw_offset_topic_->subscribe();
        if (yaw_offset && (now - yaw_offset->timestamp < ER::Utils::Constants::DEFAULT_IMU_TIMEOUT_MS)) {
            gimbal_yaw_angle_ = yaw_offset->yaw_offset_rad;
            yaw_offset_valid_ = true;
        } else {
            yaw_offset_valid_ = false;
        }
    }
}

void Commander::publish_velocity_command(const Algorithms::ChassisVelocityCmd& cmd) {
    if (chassis_cmd_topic_) {
        chassis_cmd_topic_->publish(cmd);
    }
}

void Commander::publish_zero_velocity() {
    if (chassis_cmd_topic_) {
        Algorithms::ChassisVelocityCmd cmd;
        cmd.vx = 0.0f;
        cmd.vy = 0.0f;
        cmd.vw = 0.0f;
        cmd.emergency_stop = is_emergency_stop_;
        cmd.timestamp = HAL_GetTick();
        chassis_cmd_topic_->publish(cmd);
    }
}

float Commander::apply_deadzone(float value) {
    if (fabsf(value) < config_.remote_deadzone) {
        return 0.0f;
    }
    float sign = (value >= 0.0f) ? 1.0f : -1.0f;
    return sign * (fabsf(value) - config_.remote_deadzone) / (1.0f - config_.remote_deadzone);
}

}
}
