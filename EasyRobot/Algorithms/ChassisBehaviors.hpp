#pragma once

#include "ChassisBehavior.hpp"
#include "CoordinateTransformer.hpp"
#include "PIDController.hpp"
#include <cmath>

namespace ER {
namespace Algorithms {

class FreeBehavior : public ChassisBehavior {
public:
    explicit FreeBehavior(float max_vx = 6.0f, float max_vy = 6.0f, float max_vw = 10.0f)
        : max_vx_(max_vx), max_vy_(max_vy), max_vw_(max_vw)
    {}

    void on_enter() override {}

    ChassisVelocityCmd compute(const BehaviorContext& ctx) override {
        ChassisVelocityCmd cmd;
        
        float vx_gimbal = ctx.vx_remote * max_vx_;
        float vy_gimbal = ctx.vy_remote * max_vy_;
        
        CoordinateTransformer::gimbal_to_chassis(
            vx_gimbal, vy_gimbal, -ctx.gimbal_yaw_angle,
            cmd.vx, cmd.vy
        );
        
        cmd.vw = ctx.vw_remote * max_vw_;
        cmd.timestamp = 0;
        return cmd;
    }

    void on_exit() override {}

    void reset() override {}

    const char* get_name() const override { return "FREE"; }

private:
    float max_vx_, max_vy_, max_vw_;
};

class FollowBehavior : public ChassisBehavior {
public:
    struct Config {
        float kp = 3.0f;
        float ki = 0.0f;
        float kd = 0.0f;
        float output_max = 10.0f;
        float output_min = -10.0f;
        float integral_max = 5.0f;
        float max_vx = 6.0f;
        float max_vy = 6.0f;
        float max_vw = 10.0f;
        float follow_threshold = 0.1f;
    };

    explicit FollowBehavior(const Config& config)
        : config_(config)
        , pid_()
    {
        PIDController::Config pid_cfg;
        pid_cfg.kp = config.kp;
        pid_cfg.ki = config.ki;
        pid_cfg.kd = config.kd;
        pid_cfg.output_max = config.output_max;
        pid_cfg.output_min = config.output_min;
        pid_cfg.integral_max = config.integral_max;
        pid_.set_config(pid_cfg);
    }

    void on_enter() override {
        pid_.reset();
    }

    ChassisVelocityCmd compute(const BehaviorContext& ctx) override {
        ChassisVelocityCmd cmd;
        
        float vx_gimbal = ctx.vx_remote * config_.max_vx;
        float vy_gimbal = ctx.vy_remote * config_.max_vy;
        
        CoordinateTransformer::gimbal_to_chassis(
            vx_gimbal, vy_gimbal, -ctx.gimbal_yaw_angle,
            cmd.vx, cmd.vy
        );
        
        float yaw_error = CoordinateTransformer::normalize_angle(-ctx.gimbal_yaw_angle);
        
        float vw_correction = 0.0f;
        if (fabsf(yaw_error) > config_.follow_threshold) {
            vw_correction = pid_.update(0.0f, yaw_error, ctx.dt);
        } else {
            pid_.reset();
        }
        
        cmd.vw = vw_correction + ctx.vw_remote * config_.max_vw;
        cmd.timestamp = 0;
        
        return cmd;
    }

    void on_exit() override {}

    void reset() override {
        pid_.reset();
    }

    const char* get_name() const override { return "FOLLOW"; }

private:
    Config config_;
    PIDController pid_;
};

class SpinBehavior : public ChassisBehavior {
public:
    struct Config {
        float spin_speed = 6.0f;
        float max_vx = 6.0f;
        float max_vy = 6.0f;
        float max_vw = 10.0f;
    };

    explicit SpinBehavior(const Config& config)
        : config_(config)
        , spin_direction_(1)
    {}

    void on_enter() override {
        spin_direction_ = 1;
    }

    ChassisVelocityCmd compute(const BehaviorContext& ctx) override {
        ChassisVelocityCmd cmd;
        
        float vx_gimbal = ctx.vx_remote * config_.max_vx;
        float vy_gimbal = ctx.vy_remote * config_.max_vy;
        
        CoordinateTransformer::gimbal_to_chassis(
            vx_gimbal, vy_gimbal, -ctx.gimbal_yaw_angle,
            cmd.vx, cmd.vy
        );
        
        float spin_speed = config_.spin_speed;
        if (fabsf(ctx.vw_remote) > 0.1f) {
            spin_speed = ctx.vw_remote * config_.max_vw;
        }
        
        cmd.vw = spin_speed * spin_direction_;
        cmd.timestamp = 0;
        
        return cmd;
    }

    void on_exit() override {}

    void set_spin_direction(int direction) {
        spin_direction_ = (direction >= 0) ? 1 : -1;
    }

    void set_spin_speed(float speed) {
        config_.spin_speed = speed;
    }

    void reset() override {
        spin_direction_ = 1;
    }

    const char* get_name() const override { return "SPIN"; }

private:
    Config config_;
    int spin_direction_;
};

class StopBehavior : public ChassisBehavior {
public:
    StopBehavior() = default;

    void on_enter() override {}

    ChassisVelocityCmd compute(const BehaviorContext& ctx) override {
        ChassisVelocityCmd cmd;
        cmd.vx = 0.0f;
        cmd.vy = 0.0f;
        cmd.vw = 0.0f;
        cmd.emergency_stop = true;
        cmd.timestamp = 0;
        return cmd;
    }

    void on_exit() override {}

    void reset() override {}

    const char* get_name() const override { return "STOP"; }
};

}
}
