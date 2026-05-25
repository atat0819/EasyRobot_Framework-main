#pragma once

#undef LOG_TAG
#define LOG_TAG "PID"

#include "IController.hpp"
#include "../Core/EasyLog.hpp"
#include <cstdint>

namespace ER {

class PIDController : public Algorithms::IController {
public:
    struct Config {
        float kp;
        float ki;
        float kd;
        float output_max;
        float output_min;
        float integral_max;
    };

    PIDController() = default;

    explicit PIDController(const Config& config)
        : kp_(config.kp),
          ki_(config.ki),
          kd_(config.kd),
          output_max_(config.output_max),
          output_min_(config.output_min),
          integral_max_(config.integral_max),
          integral_(0.0f),
          prev_error_(0.0f),
          first_update_(true),
          debug_enabled_(false),
          log_interval_(100),
          log_counter_(0),
          name_("PID")
    {}

    PIDController(const PIDController& other)
        : kp_(other.kp_),
          ki_(other.ki_),
          kd_(other.kd_),
          output_max_(other.output_max_),
          output_min_(other.output_min_),
          integral_max_(other.integral_max_),
          target_(other.target_),
          integral_(other.integral_),
          prev_error_(other.prev_error_),
          first_update_(other.first_update_),
          debug_enabled_(other.debug_enabled_),
          log_interval_(other.log_interval_),
          log_counter_(other.log_counter_),
          name_(other.name_)
    {}

    PIDController& operator=(const PIDController& other) {
        if (this != &other) {
            kp_ = other.kp_;
            ki_ = other.ki_;
            kd_ = other.kd_;
            output_max_ = other.output_max_;
            output_min_ = other.output_min_;
            integral_max_ = other.integral_max_;
            target_ = other.target_;
            integral_ = other.integral_;
            prev_error_ = other.prev_error_;
            first_update_ = other.first_update_;
            debug_enabled_ = other.debug_enabled_;
            log_interval_ = other.log_interval_;
            log_counter_ = other.log_counter_;
            name_ = other.name_;
        }
        return *this;
    }

    void set_config(const Config& config) {
        kp_ = config.kp;
        ki_ = config.ki;
        kd_ = config.kd;
        output_max_ = config.output_max;
        output_min_ = config.output_min;
        integral_max_ = config.integral_max;
    }

    Config get_config() const {
        Config config;
        config.kp = kp_;
        config.ki = ki_;
        config.kd = kd_;
        config.output_max = output_max_;
        config.output_min = output_min_;
        config.integral_max = integral_max_;
        return config;
    }

    void set_target(float target) {
        target_ = target;
    }

    float get_target() const {
        return target_;
    }

    float update(float current_value, float dt) {
        if (dt <= 0.0f) {
            return 0.0f;
        }

        float error = target_ - current_value;

        float p_term = kp_ * error;

        integral_ += error * dt;
        if (integral_ > integral_max_) {
            integral_ = integral_max_;
        } else if (integral_ < -integral_max_) {
            integral_ = -integral_max_;
        }
        float i_term = ki_ * integral_;

        float d_term = 0.0f;
        if (!first_update_) {
            d_term = kd_ * (error - prev_error_) / dt;
        }
        prev_error_ = error;
        first_update_ = false;

        float output = p_term + i_term + d_term;

        // Anti-windup: clamp output and stop integral accumulation when saturated
        if (output > output_max_) {
            output = output_max_;
            // Don't let integral grow further in the saturated direction
            if (error > 0.0f && ki_ > 0.0f) {
                integral_ = (output_max_ - p_term - d_term) / ki_;
                if (integral_ < 0.0f) integral_ = 0.0f;
            }
        } else if (output < output_min_) {
            output = output_min_;
            if (error < 0.0f && ki_ > 0.0f) {
                integral_ = (output_min_ - p_term - d_term) / ki_;
                if (integral_ > 0.0f) integral_ = 0.0f;
            }
        }

        if (debug_enabled_) {
            log_counter_++;
            if (log_counter_ >= log_interval_) {
                log_counter_ = 0;
                int target_int = static_cast<int>(target_ * 100);
                int current_int = static_cast<int>(current_value * 100);
                int error_int = static_cast<int>(error * 100);
                int p_term_int = static_cast<int>(p_term);
                int i_term_int = static_cast<int>(i_term);
                int d_term_int = static_cast<int>(d_term);
                int output_int = static_cast<int>(output);
                
                LOG_D("T:%.2f | C:%.2f | E:%.2f | P:%d | I:%d | D:%d | Out:%d",
                                  target_, current_value, error,
                                  p_term_int, i_term_int, d_term_int, output_int);
            }
        }

        return output;
    }

    float update(float target, float feedback, float dt) override {
        set_target(target);
        return update(feedback, dt);
    }

    void reset() override {
        integral_ = 0.0f;
        prev_error_ = 0.0f;
        first_update_ = true;
    }

    float get_error() const {
        return prev_error_;
    }

    float get_integral() const {
        return integral_;
    }

    void set_debug(bool enabled, uint32_t interval = 100, const char* name = "PID") {
        debug_enabled_ = enabled;
        log_interval_ = interval;
        name_ = name;
    }

    void enable_debug(uint32_t interval = 100) {
        debug_enabled_ = true;
        log_interval_ = interval;
    }

    void disable_debug() {
        debug_enabled_ = false;
    }

private:
    float kp_{0.0f};
    float ki_{0.0f};
    float kd_{0.0f};
    float output_max_{0.0f};
    float output_min_{0.0f};
    float integral_max_{0.0f};

    float target_{0.0f};
    float integral_{0.0f};
    float prev_error_{0.0f};
    bool first_update_{true};
    
    bool debug_enabled_{false};
    uint32_t log_interval_{100};
    uint32_t log_counter_{0};
    const char* name_{"PID"};
};

}
