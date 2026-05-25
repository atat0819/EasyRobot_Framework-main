#pragma once

#include "IController.hpp"
#include "IFeedforward.hpp"
#include "../Core/FastTopic.hpp"
#include "../Core/Types.hpp"
#include <cstdint>

namespace ER {
namespace Algorithms {

enum class AxisControlMode : uint8_t {
    POSITION = 0,
    VELOCITY,
    CASCADE,
    POSITION_SHORTEST
};

struct AxisState {
    float position = 0.0f;
    float velocity = 0.0f;
    float torque = 0.0f;
    uint32_t timestamp = 0;
};

struct AxisConfig {
    IController* position_controller = nullptr;
    IController* velocity_controller = nullptr;
    IFeedforward* feedforward = nullptr;
    AxisControlMode mode = AxisControlMode::POSITION;
    float output_max = 30000.0f;
    float output_min = -30000.0f;
    float position_offset = 0.0f;
    bool enabled = true;
};

class GimbalAxis {
public:
    GimbalAxis(const char* name, const AxisConfig& config)
        : name_(name)
        , config_(config)
        , target_position_(0.0f)
        , target_velocity_(0.0f)
        , output_(0.0f)
        , initialized_(false)
    {}

    void set_target_position(float pos) {
        target_position_ = pos;
    }

    void set_target_velocity(float vel) {
        target_velocity_ = vel;
    }

    float update(const AxisState& state, float dt) {
        if (!config_.enabled) {
            output_ = 0.0f;
            return output_;
        }

        float position_error = target_position_ - state.position;

        if (config_.mode == AxisControlMode::CASCADE) {
            if (config_.position_controller && config_.velocity_controller) {
                float vel_target = config_.position_controller->update(
                    target_position_, state.position, dt);
                vel_target = clamp(vel_target, -1000.0f, 1000.0f);
                output_ = config_.velocity_controller->update(
                    vel_target, state.velocity, dt);
            }
        } else if (config_.mode == AxisControlMode::POSITION) {
            if (config_.position_controller) {
                output_ = config_.position_controller->update(
                    target_position_, state.position, dt);
            }
        } else if (config_.mode == AxisControlMode::POSITION_SHORTEST) {
            if (config_.position_controller) {
                constexpr float ENCODER_RANGE = 8192.0f;
                constexpr float HALF_RANGE = 4096.0f;
                
                float error = target_position_ - state.position;
                
                while (error > HALF_RANGE) {
                    error -= ENCODER_RANGE;
                }
                while (error < -HALF_RANGE) {
                    error += ENCODER_RANGE;
                }
                
                float virtual_target = state.position + error;
                output_ = config_.position_controller->update(
                    virtual_target, state.position, dt);
            }
        } else {
            if (config_.velocity_controller) {
                output_ = config_.velocity_controller->update(
                    target_velocity_, state.velocity, dt);
            }
        }

        if (config_.feedforward) {
            output_ += config_.feedforward->compute(target_position_);
        }

        output_ = clamp(output_, config_.output_min, config_.output_max);
        return output_;
    }

    void reset() {
        if (config_.position_controller) {
            config_.position_controller->reset();
        }
        if (config_.velocity_controller) {
            config_.velocity_controller->reset();
        }
        if (config_.feedforward) {
            config_.feedforward->reset();
        }
        target_position_ = 0.0f;
        target_velocity_ = 0.0f;
        output_ = 0.0f;
    }

    const char* get_name() const { return name_; }
    float get_output() const { return output_; }
    float get_target_position() const { return target_position_; }
    float get_target_velocity() const { return target_velocity_; }
    bool is_initialized() const { return initialized_; }
    void set_initialized(bool init) { initialized_ = init; }

    void set_position_controller(IController* ctrl) {
        config_.position_controller = ctrl;
    }

    void set_velocity_controller(IController* ctrl) {
        config_.velocity_controller = ctrl;
    }

    void set_feedforward(IFeedforward* ff) {
        config_.feedforward = ff;
    }

    void set_enabled(bool enabled) {
        config_.enabled = enabled;
    }

private:
    float clamp(float val, float min_val, float max_val) {
        if (val > max_val) return max_val;
        if (val < min_val) return min_val;
        return val;
    }

    const char* name_;
    AxisConfig config_;
    float target_position_;
    float target_velocity_;
    float output_;
    bool initialized_;
};

}
}
