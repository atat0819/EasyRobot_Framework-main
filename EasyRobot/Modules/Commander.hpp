#pragma once

#include "../Core/BaseModule.hpp"
#include "../Core/FastTopic.hpp"
#include "../Core/Types.hpp"
#include "../Core/InputMapper.hpp"
#include "topics.hpp"
#include "../Algorithms/ChassisBehavior.hpp"
#include "../Algorithms/ChassisBehaviors.hpp"
#include "../Algorithms/CoordinateTransformer.hpp"
#include <cstdint>
#include <unordered_map>
#include <functional>
#include <string>

extern "C" {
#include "stm32f4xx_hal.h"
}

namespace ER {
namespace Modules {

struct CommanderConfig {
    float max_vx = 6.0f;
    float max_vy = 6.0f;
    float max_vw = 10.0f;
    float remote_deadzone = 0.05f;
    uint32_t switch_debounce_ms = 150;
    const char* default_mode = "STOP";
    
    Algorithms::FollowBehavior::Config follow_config;
    Algorithms::SpinBehavior::Config spin_config;
    
    TopicId remote_topic = TopicId::INVALID;
    TopicId imu_topic = TopicId::INVALID;
    TopicId yaw_offset_topic = TopicId::INVALID;
    TopicId chassis_cmd_topic = TopicId::INVALID;
    TopicId gimbal_cmd_topic = TopicId::INVALID;
};

class Commander : public BaseModule {
public:
    Commander(const char* name, Frequency freq, const CommanderConfig& config);
    ~Commander();

    Commander(Commander&& other) noexcept;
    Commander& operator=(Commander&& other) noexcept;
    Commander(const Commander&) = delete;
    Commander& operator=(const Commander&) = delete;

    bool on_init() override;
    void on_update() override;
    void on_error(uint32_t code) override;
    void on_stop() override;
    bool on_resume() override;

    void register_behavior(const char* mode_name, Algorithms::IChassisBehavior* behavior);
    bool switch_mode(const char* mode_name);
    const char* get_current_mode() const;
    
    void bind_input_actions();
    
    void set_speed_multiplier(float multiplier);
    float get_speed_multiplier() const { return speed_multiplier_; }

private:
    void update_from_remote();
    void update_mode_from_input();
    void publish_velocity_command(const Algorithms::ChassisVelocityCmd& cmd);
    void publish_zero_velocity();
    
    float apply_deadzone(float value);

    CommanderConfig config_;
    
    std::unordered_map<std::string, Algorithms::IChassisBehavior*> behavior_registry_;
    Algorithms::IChassisBehavior* current_behavior_ = nullptr;
    std::string current_mode_name_;
    
    FastTopic<RemoteData>* remote_topic_ = nullptr;
    FastTopic<IMUData>* imu_topic_ = nullptr;
    FastTopic<GimbalYawOffset>* yaw_offset_topic_ = nullptr;
    FastTopic<Algorithms::ChassisVelocityCmd>* chassis_cmd_topic_ = nullptr;
    FastTopic<Algorithms::GimbalAngleCmd>* gimbal_cmd_topic_ = nullptr;
    
    uint32_t last_update_time_ = 0;
    float speed_multiplier_ = 1.0f;
    bool is_emergency_stop_ = false;
    bool yaw_offset_valid_ = false;
    float gimbal_yaw_angle_ = 0.0f;
    
    Algorithms::BehaviorContext behavior_ctx_;
    
    uint32_t log_counter_ = 0;
};

}
}
