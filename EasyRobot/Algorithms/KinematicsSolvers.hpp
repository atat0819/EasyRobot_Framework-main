#pragma once

#include "IKinematicsSolver.hpp"
#include "Common/Utils.hpp"
#include <cmath>

namespace ER {
namespace Algorithms {

using namespace ER::Utils::Constants;

class MecanumSolver : public IKinematicsSolver {
public:
    struct Config {
        float wheel_radius = 0.05f;
        float wheelbase_x = 0.4f;
        float wheelbase_y = 0.3f;
        float gear_ratio = 1.0f;
        float wheel_direction[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    };

    explicit MecanumSolver(const Config& config)
        : config_(config)
    {}

    uint8_t get_wheel_count() const override { return 4; }

    void inverse_kinematics(float vx, float vy, float vw, WheelOutput* out) override {
        float r = config_.wheel_radius;
        float lx = config_.wheelbase_x;
        float ly = config_.wheelbase_y;
        float k = config_.gear_ratio;
        
        float v[4] = {
            -(vx + vy + vw * (lx + ly)),
            (vx - vy - vw * (lx + ly)),
            -(vx - vy + vw * (lx + ly)),
            (vx + vy - vw * (lx + ly))
        };
        
        for (int i = 0; i < 4; i++) {
            out[i].speed = v[i] / r * k * config_.wheel_direction[i] * RAD_PER_SEC_TO_RPM;
        }
    }

    void forward_kinematics(const float* wheel_speeds, ChassisOdometry& odom) override {
        float r = config_.wheel_radius;
        float lx = config_.wheelbase_x;
        float ly = config_.wheelbase_y;
        float k = config_.gear_ratio;
        
        float w[4];
        for (int i = 0; i < 4; i++) {
            w[i] = wheel_speeds[i] * RPM_TO_RAD_PER_SEC / k * config_.wheel_direction[i];
        }
        
        odom.vx = (-w[0] + w[1] - w[2] + w[3]) * r / 4.0f;
        odom.vy = (-w[0] - w[1] + w[2] - w[3]) * r / 4.0f;
        odom.vw = (-w[0] + w[1] - w[2] + w[3]) * r / (4.0f * (lx + ly));
    }

    const char* get_solver_name() const override { return "MecanumSolver"; }

private:
    Config config_;
};

class OmniSolver : public IKinematicsSolver {
public:
    struct Config {
        float radius = 0.2f;
        float scaling = 0.04f;
        float wheel_azimuth[4] = {0.785f, 2.356f, 3.927f, 5.498f};
        float wheel_direction[4] = {0.785f, 2.356f, 3.927f, 5.498f};
    };

    explicit OmniSolver(const Config& config)
        : config_(config)
    {}

    uint8_t get_wheel_count() const override { return 4; }

    void inverse_kinematics(float vx, float vy, float vw, WheelOutput* out) override {
        float R = config_.radius;
        float S = config_.scaling;
        
        for (int i = 0; i < 4; i++) {
            float azimuth = config_.wheel_azimuth[i];
            float direction = config_.wheel_direction[i];
            
            out[i].speed = (cosf(azimuth) * vx +
                           sinf(azimuth) * vy +
                           vw * R * sinf(azimuth - direction)) / S;
            out[i].angle = 0.0f;
        }
    }

    void forward_kinematics(const float* wheel_speeds, ChassisOdometry& odom) override {
        float S = config_.scaling;
        
        float vx_sum = 0.0f, vy_sum = 0.0f, vw_sum = 0.0f;
        
        for (int i = 0; i < 4; i++) {
            float azimuth = config_.wheel_azimuth[i];
            float direction = config_.wheel_direction[i];
            float w = wheel_speeds[i];
            
            vx_sum += w * S * cosf(azimuth);
            vy_sum += w * S * sinf(azimuth);
            float delta_angle = azimuth - direction;
            vw_sum += (w * S * sinf(delta_angle)) / config_.radius;
        }
        
        odom.vx = vx_sum / 2.0f;
        odom.vy = vy_sum / 2.0f;
        odom.vw = vw_sum / 4.0f;
    }

    const char* get_solver_name() const override { return "OmniSolver"; }

private:
    Config config_;
};

class DifferentialSolver : public IKinematicsSolver {
public:
    struct Config {
        float wheel_radius = 0.05f;
        float wheelbase = 0.4f;
        float gear_ratio = 1.0f;
    };

    explicit DifferentialSolver(const Config& config)
        : config_(config)
    {}

    uint8_t get_wheel_count() const override { return 2; }

    void inverse_kinematics(float vx, float vy, float vw, WheelOutput* out) override {
        (void)vy;
        
        float r = config_.wheel_radius;
        float L = config_.wheelbase;
        float k = config_.gear_ratio;
        
        float v_left = (vx - vw * L / 2.0f) / r * k;
        float v_right = (vx + vw * L / 2.0f) / r * k;
        
        out[0].speed = v_left;
        out[1].speed = v_right;
    }

    void forward_kinematics(const float* wheel_speeds, ChassisOdometry& odom) override {
        float r = config_.wheel_radius;
        float L = config_.wheelbase;
        float k = config_.gear_ratio;
        
        float w_left = wheel_speeds[0] / k;
        float w_right = wheel_speeds[1] / k;
        
        odom.vx = (w_left + w_right) * r / 2.0f;
        odom.vy = 0.0f;
        odom.vw = (w_right - w_left) * r / L;
    }

    const char* get_solver_name() const override { return "DifferentialSolver"; }

private:
    Config config_;
};

class StringWheelSolver : public IKinematicsSolver {
public:
    struct Config {
        float wheel_radius = 0.05f;
        float wheelbase_radius = 0.2f;
        float wheel_scaling = 0.04f;
        float wheel_azimuth[4] = {0.785f, 2.356f, 3.927f, 5.498f};
        float phase[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        float gear_ratio = 1.0f;
    };

    explicit StringWheelSolver(const Config& config)
        : config_(config)
        , current_steer_angles_{0.0f, 0.0f, 0.0f, 0.0f}
    {}

    uint8_t get_wheel_count() const override { return 4; }

    void inverse_kinematics(float vx, float vy, float vw, WheelOutput* out) override {
        float R = config_.wheelbase_radius;
        float S = config_.wheel_scaling;
        float k = config_.gear_ratio;
        
        for (int i = 0; i < 4; i++) {
            float tmp_velocity_x = vx - vw * R * sinf(config_.wheel_azimuth[i]);
            float tmp_velocity_y = vy + vw * R * cosf(config_.wheel_azimuth[i]);
            float tmp_velocity_modulus = sqrtf(tmp_velocity_x * tmp_velocity_x + tmp_velocity_y * tmp_velocity_y) / S;
            
            float motor_wheel = tmp_velocity_modulus * RAD_PER_SEC_TO_RPM * k;
            float motor_direction;
            
            if (tmp_velocity_modulus < 0.05f) {
                motor_direction = current_steer_angles_[i];
                motor_wheel = 0.0f;
            } else {
                motor_direction = atan2f(tmp_velocity_y, tmp_velocity_x) + config_.phase[i];
            }
            
            float tmp_delta_angle = ER::Utils::normalize_angle(motor_direction - current_steer_angles_[i]);
            
            if (-HALF_PI <= tmp_delta_angle && tmp_delta_angle <= HALF_PI) {
                out[i].angle = tmp_delta_angle + current_steer_angles_[i];
                out[i].speed = motor_wheel;
            } else {
                out[i].angle = ER::Utils::normalize_angle(tmp_delta_angle + PI) + current_steer_angles_[i];
                out[i].speed = -motor_wheel;
            }
        }
    }

    void forward_kinematics(const float* wheel_speeds, ChassisOdometry& odom) override {
        float S = config_.wheel_scaling;
        
        float vx_sum = 0.0f, vy_sum = 0.0f, vw_sum = 0.0f;
        
        for (int i = 0; i < 4; i++) {
            float w = wheel_speeds[i];
            float angle = current_steer_angles_[i];
            
            vx_sum += w * S * cosf(angle - config_.phase[i]);
            vy_sum += w * S * sinf(angle - config_.phase[i]);
            vw_sum += (w * S * sinf((angle - config_.phase[i]) - config_.wheel_azimuth[i])) / config_.wheelbase_radius;
        }
        
        odom.vx = vx_sum / 4.0f;
        odom.vy = vy_sum / 4.0f;
        odom.vw = vw_sum / 4.0f;
    }

    const char* get_solver_name() const override { return "StringWheelSolver"; }
    
    void update_steer_angles(const float* angles) {
        for (int i = 0; i < 4; i++) {
            current_steer_angles_[i] = angles[i];
        }
    }

private:
    Config config_;
    float current_steer_angles_[4];
};

}
}
