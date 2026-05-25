#pragma once

#undef LOG_TAG
#define LOG_TAG "LK_Motor"

#include "MotorDriver.hpp"
#include "../Core/CANBus.hpp"
#include "../Core/EventDispatcher.hpp"
#include "../Core/EasyLog.hpp"
#include "hardware_pool.hpp"
#include <cstdint>
#include <cstring>
#include <cmath>

namespace ER {
namespace Drivers {

namespace LK {

struct MotorParameters {
    double reduction_ratio;
    double torque_constant;
    double feedback_current_max;
    double current_max;
    double encoder_resolution;

    double encoder_to_deg;
    double rpm_to_radps;
    double encoder_to_rpm;
    double current_to_torque_coefficient;
    double feedback_to_current_coefficient;
    double deg_to_real;

    static constexpr double deg_to_rad = 0.017453292519611;
    static constexpr double rad_to_deg = 57.295779513082323;
    static constexpr double PI = 3.14159265358979323846;

    MotorParameters(double rr, double tc, double fmc, double mc, double er)
        : reduction_ratio(rr), torque_constant(tc), feedback_current_max(fmc),
          current_max(mc), encoder_resolution(er)
    {
        encoder_to_deg = 360.0 / encoder_resolution;
        rpm_to_radps = 1.0 / reduction_ratio / 60.0 * 2.0 * PI;
        encoder_to_rpm = 1.0 / reduction_ratio;
        current_to_torque_coefficient = reduction_ratio * torque_constant / feedback_current_max * current_max;
        feedback_to_current_coefficient = current_max / feedback_current_max;
        deg_to_real = 1.0 / reduction_ratio;
    }
};

struct LKMotorFeedback {
    uint8_t cmd;
    uint8_t temperature;
    int16_t current_raw;
    int16_t velocity_raw;
    uint16_t angle_raw;
    uint32_t timestamp;

    double angle_deg;
    double angle_rad;
    double velocity_rpm;
    double velocity_rad;
    double current_a;
    double torque_nm;
    double last_angle_deg;
    double total_angle_deg;
};

enum class LKMotorState : uint8_t {
    IDLE = 0,
    CLEARING_ERROR = 1,
    WAITING_ENABLE = 2,
    WAITING_CONFIRM = 3,
    ENABLED = 4,
    ERROR = 5,
};

}

class LK_MotorBase : public MotorDriver {
public:
    LK_MotorBase()
        : MotorDriver("LK_Motor", Frequency::Freq_1000Hz, nullptr, 0,
                       static_cast<TopicId>(0), static_cast<TopicId>(0))
        , bus_name_(nullptr)
        , motor_id_(0)
        , params_(10.0, 0.06, 4096, 2.7, 65536.0)
        , lk_state_(LK::LKMotorState::IDLE)
        , lk_feedback_{}
        , has_received_feedback_(false)
        , state_enter_time_(0)
        , retry_count_(0)
        , multi_angle_initialized_(false)
        , allow_multi_angle_(true)
    {}

    LK_MotorBase(const char* name, const char* bus_name, uint16_t motor_id,
                 TopicId topic_fb, TopicId topic_cmd,
                 const LK::MotorParameters& params,
                 uint32_t frequency = 1000)
        : MotorDriver(name, HzToFreq(frequency), nullptr, 0x140 + (motor_id & 0xFF),
                       topic_fb, topic_cmd)
        , bus_name_(bus_name)
        , motor_id_(motor_id & 0xFF)
        , params_(params)
        , lk_state_(LK::LKMotorState::IDLE)
        , lk_feedback_{}
        , has_received_feedback_(false)
        , state_enter_time_(0)
        , retry_count_(0)
        , multi_angle_initialized_(false)
        , allow_multi_angle_(true)
    {
        can_id_ = 0x140 + motor_id_;
    }

    LK_MotorBase(LK_MotorBase&& other) noexcept
        : MotorDriver(std::move(other))
        , bus_name_(other.bus_name_)
        , motor_id_(other.motor_id_)
        , params_(other.params_)
        , lk_state_(other.lk_state_)
        , lk_feedback_(other.lk_feedback_)
        , has_received_feedback_(other.has_received_feedback_)
        , state_enter_time_(other.state_enter_time_)
        , retry_count_(other.retry_count_)
        , multi_angle_initialized_(other.multi_angle_initialized_)
        , allow_multi_angle_(other.allow_multi_angle_)
    {
        other.bus_name_ = nullptr;
    }

    LK_MotorBase& operator=(LK_MotorBase&& other) noexcept {
        if (this != &other) {
            MotorDriver::operator=(std::move(other));
            bus_name_ = other.bus_name_;
            motor_id_ = other.motor_id_;
            params_ = other.params_;
            lk_state_ = other.lk_state_;
            lk_feedback_ = other.lk_feedback_;
            has_received_feedback_ = other.has_received_feedback_;
            state_enter_time_ = other.state_enter_time_;
            retry_count_ = other.retry_count_;
            multi_angle_initialized_ = other.multi_angle_initialized_;
            allow_multi_angle_ = other.allow_multi_angle_;
            other.bus_name_ = nullptr;
        }
        return *this;
    }

    bool on_init() override {
        if (!bus_ && bus_name_) {
            bus_ = HardwarePool::get_can_bus(bus_name_);
        }
        if (!bus_) {
            set_error(0x01);
            LOG_E("LK Motor Error: CAN_Bus '%s' not found",
                              name, bus_name_ ? bus_name_ : "null");
            return false;
        }
        bus_->attach_device(can_id_, this);
        transition_lk_state(LK::LKMotorState::CLEARING_ERROR);
        clear_error();
        LOG_I("LK Motor initialized, Bus: %s, Motor ID: %d, CAN ID: 0x%03X",
                          bus_name_, motor_id_, can_id_);
        return true;
    }

    void on_can_rx(uint8_t* data, uint32_t len) override {
        if (len < 8) return;

        lk_feedback_.cmd = data[0];
        lk_feedback_.temperature = data[1];
        lk_feedback_.current_raw = static_cast<int16_t>((data[3] << 8) | data[2]);
        lk_feedback_.velocity_raw = static_cast<int16_t>((data[5] << 8) | data[4]);
        lk_feedback_.angle_raw = static_cast<uint16_t>((data[7] << 8) | data[6]);
        lk_feedback_.timestamp = HAL_GetTick();

        has_received_feedback_ = true;

        update_units();
        update_multi_angle();

        rx_log_counter_++;
        if (rx_log_counter_ <= 5 || rx_log_counter_ % 1000 == 0) {
            int32_t angle_x10 = static_cast<int32_t>(lk_feedback_.angle_deg * 10);
            int32_t vel_x10 = static_cast<int32_t>(lk_feedback_.velocity_rpm * 10);
            int32_t cur_x100 = static_cast<int32_t>(lk_feedback_.current_a * 100);
            LOG_D("CAN RX: cmd=0x%02X angle=%d.%d deg vel=%d.%d rpm cur=%d.%02d A temp=%u",
                              lk_feedback_.cmd,
                              angle_x10 / 10, angle_x10 >= 0 ? (angle_x10 % 10) : (-angle_x10 % 10),
                              vel_x10 / 10, vel_x10 >= 0 ? (vel_x10 % 10) : (-vel_x10 % 10),
                              cur_x100 / 100, cur_x100 >= 0 ? (cur_x100 % 100) : (-cur_x100 % 100),
                              lk_feedback_.temperature);
        }

        MotorFeedback fb;
        fb.angle = static_cast<int16_t>(lk_feedback_.total_angle_deg * 8192.0f / 360.0f);
        fb.speed = static_cast<int16_t>(lk_feedback_.velocity_rpm);
        fb.torque = static_cast<int16_t>(lk_feedback_.torque_nm * 1000.0f);
        fb.temperature = lk_feedback_.temperature;
        fb.timestamp = lk_feedback_.timestamp;
        
        fb_log_counter_++;
        if (fb_log_counter_ <= 5 || fb_log_counter_ % 1000 == 0) {
            int total_x10 = static_cast<int>(lk_feedback_.total_angle_deg * 10);
            LOG_D("FB: total_angle=%d.%d deg fb.angle=%d",
                total_x10 / 10, total_x10 >= 0 ? (total_x10 % 10) : (-total_x10 % 10),
                fb.angle);
        }
        
        publish_feedback(fb);

        if (lk_state_ == LK::LKMotorState::WAITING_CONFIRM && lk_feedback_.cmd == 0x88) {
            transition_lk_state(LK::LKMotorState::ENABLED);
            LOG_I("LK Motor enabled");
        }
    }
    
    void on_update() override {
        run_state_machine();

        if (lk_state_ == LK::LKMotorState::ENABLED) {
            uint32_t now = HAL_GetTick();
            uint32_t last_rx = last_rx_time_.load(std::memory_order_acquire);
            bool is_off = offline_.load(std::memory_order_acquire);

            if (last_rx != 0 && (now - last_rx) > state_watch_.getTimeout()) {
                if (!is_off) {
                    offline_.store(true, std::memory_order_release);
                    emit_motor_offline(static_cast<uint8_t>(motor_id_));
                }
                safe_shutdown();
                transition_lk_state(LK::LKMotorState::CLEARING_ERROR);
                return;
            }

            const MotorCommand* cmd = cmd_topic_->subscribe();
            if (cmd && !is_off) {
                apply_command(cmd->current);
            } else {
                ctrl_torque(0);
            }
        }
    }
    
    void on_error(uint32_t code) override {
        LOG_E("Error: 0x%08X", code);
        safe_shutdown();
        transition_lk_state(LK::LKMotorState::ERROR);
    }
    
    void on_stop() override {
        safe_shutdown();
        transition_lk_state(LK::LKMotorState::IDLE);
        has_received_feedback_ = false;
        offline_.store(true, std::memory_order_release);
        LOG_I("Motor stopped");
    }
    
    bool on_resume() override {
        has_received_feedback_ = false;
        offline_.store(false, std::memory_order_release);
        transition_lk_state(LK::LKMotorState::CLEARING_ERROR);
        clear_error();
        LOG_I("Motor resumed");
        return true;
    }

    constexpr uint32_t get_frequency() const { return 1000; }

    LK::LKMotorState get_lk_state() const { return lk_state_; }
    const LK::LKMotorFeedback& get_lk_feedback() const { return lk_feedback_; }
    bool is_lk_enabled() const { return lk_state_ == LK::LKMotorState::ENABLED; }

    void set_allow_multi_angle(bool allow) { allow_multi_angle_ = allow; }
    double get_total_angle_deg() const { return lk_feedback_.total_angle_deg; }
    double get_angle_deg() const { return lk_feedback_.angle_deg; }
    double get_velocity_rpm() const { return lk_feedback_.velocity_rpm; }
    double get_current_a() const { return lk_feedback_.current_a; }
    double get_torque_nm() const { return lk_feedback_.torque_nm; }

    void ctrl_torque(int16_t torque) {
        if (!bus_) return;
        if (torque > 2048) torque = 2048;
        if (torque < -2048) torque = -2048;

        uint8_t data[8] = {
            0xA1,
            0x00,
            0x00,
            0x00,
            static_cast<uint8_t>(torque & 0xFF),
            static_cast<uint8_t>((torque >> 8) & 0xFF),
            0x00,
            0x00
        };
        bus_->send_no_wait(can_id_, data, 8);
    }

    void ctrl_position(int32_t angle_001deg, uint16_t max_speed) {
        if (!bus_) return;

        uint8_t data[8] = {
            0xA4,
            0x00,
            static_cast<uint8_t>(max_speed & 0xFF),
            static_cast<uint8_t>((max_speed >> 8) & 0xFF),
            static_cast<uint8_t>(angle_001deg & 0xFF),
            static_cast<uint8_t>((angle_001deg >> 8) & 0xFF),
            static_cast<uint8_t>((angle_001deg >> 16) & 0xFF),
            static_cast<uint8_t>((angle_001deg >> 24) & 0xFF)
        };
        bus_->send_no_wait(can_id_, data, 8);
    }

protected:
    void update_units() {
        const auto& p = params_;

        double current_angle_deg = lk_feedback_.angle_raw * p.encoder_to_deg;

        lk_feedback_.angle_deg = current_angle_deg;
        lk_feedback_.angle_rad = current_angle_deg * p.deg_to_rad;
        lk_feedback_.velocity_rpm = lk_feedback_.velocity_raw * p.encoder_to_rpm;
        lk_feedback_.velocity_rad = lk_feedback_.velocity_raw * p.rpm_to_radps;
        lk_feedback_.current_a = lk_feedback_.current_raw * p.feedback_to_current_coefficient;
        lk_feedback_.torque_nm = lk_feedback_.current_raw * p.current_to_torque_coefficient;
    }

    void update_multi_angle() {
        if (!allow_multi_angle_) {
            lk_feedback_.total_angle_deg = lk_feedback_.angle_deg;
            return;
        }

        if (lk_feedback_.angle_deg < 1.0 || lk_feedback_.angle_deg > 359.0) {
            if (!multi_angle_initialized_) {
                return;
            }
        }

        if (!multi_angle_initialized_) {
            lk_feedback_.last_angle_deg = lk_feedback_.angle_deg;
            lk_feedback_.total_angle_deg = lk_feedback_.angle_deg;
            multi_angle_initialized_ = true;
            return;
        }

        double delta = lk_feedback_.angle_deg - lk_feedback_.last_angle_deg;

        if (delta > 180.0) {
            delta -= 360.0;
        } else if (delta < -180.0) {
            delta += 360.0;
        }

        lk_feedback_.total_angle_deg += delta;
        lk_feedback_.last_angle_deg = lk_feedback_.angle_deg;
    }

    void run_state_machine() {
        uint32_t now = HAL_GetTick();
        uint32_t elapsed = now - state_enter_time_;

        switch (lk_state_) {
            case LK::LKMotorState::IDLE:
                break;

            case LK::LKMotorState::CLEARING_ERROR:
                send_clear_error();
                transition_lk_state(LK::LKMotorState::WAITING_ENABLE);
                break;

            case LK::LKMotorState::WAITING_ENABLE:
                if (elapsed > 10) {
                    send_enable();
                    transition_lk_state(LK::LKMotorState::WAITING_CONFIRM);
                }
                break;

            case LK::LKMotorState::WAITING_CONFIRM:
                if (elapsed > 200) {
                    retry_count_++;
                    if (retry_count_ > 10) {
                        transition_lk_state(LK::LKMotorState::ERROR);
                        LOG_E("LK Motor '%s' enable failed after %d retries",
                                          name, retry_count_);
                    } else {
                        send_enable();
                        state_enter_time_ = now;
                    }
                }
                break;

            case LK::LKMotorState::ENABLED:
                break;

            case LK::LKMotorState::ERROR:
                if (elapsed > 500) {
                    retry_count_ = 0;
                    transition_lk_state(LK::LKMotorState::CLEARING_ERROR);
                }
                break;
        }
    }

    void transition_lk_state(LK::LKMotorState new_state) {
        lk_state_ = new_state;
        state_enter_time_ = HAL_GetTick();

        if (new_state == LK::LKMotorState::CLEARING_ERROR) {
            retry_count_ = 0;
            has_received_feedback_ = false;
        }
    }

    void send_enable() {
        if (!bus_) return;
        uint8_t data[8] = {0x88, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        bus_->send_no_wait(can_id_, data, 8);
    }

    void send_disable() {
        if (!bus_) return;
        uint8_t data[8] = {0x81, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        bus_->send_no_wait(can_id_, data, 8);
    }

    void send_clear_error() {
        if (!bus_) return;
        uint8_t data[8] = {0x9B, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        bus_->send_no_wait(can_id_, data, 8);
    }

    void apply_command(int16_t current) override {
        if (!bus_ || lk_state_ != LK::LKMotorState::ENABLED) return;
        int16_t torque_cmd = current;
        if (torque_cmd > 2048) torque_cmd = 2048;
        if (torque_cmd < -2048) torque_cmd = -2048;

        uint8_t data[8] = {
            0xA1,
            0x00,
            0x00,
            0x00,
            static_cast<uint8_t>(torque_cmd & 0xFF),
            static_cast<uint8_t>((torque_cmd >> 8) & 0xFF),
            0x00,
            0x00
        };
        bus_->send_no_wait(can_id_, data, 8);
    }

    void safe_shutdown() override {
        send_disable();
    }

protected:
    const char* bus_name_;
    uint8_t motor_id_;
    LK::MotorParameters params_;
    LK::LKMotorState lk_state_;
    LK::LKMotorFeedback lk_feedback_;
    bool has_received_feedback_;
    uint32_t state_enter_time_;
    uint32_t retry_count_;
    bool multi_angle_initialized_;
    bool allow_multi_angle_;
    uint32_t rx_log_counter_ = 0;
    uint32_t fb_log_counter_ = 0;
};

class LK4010_Motor : public LK_MotorBase {
public:
    LK4010_Motor()
        : LK_MotorBase("LK4010", nullptr, 0,
                        static_cast<TopicId>(0), static_cast<TopicId>(0),
                        LK::MotorParameters(10.0, 0.06, 4096, 2.7, 65536.0))
    {}

    LK4010_Motor(const char* name, const char* bus_name, uint16_t motor_id,
                 TopicId topic_fb, TopicId topic_cmd,
                 uint32_t frequency = 1000)
        : LK_MotorBase(name, bus_name, motor_id, topic_fb, topic_cmd,
                        LK::MotorParameters(10.0, 0.06, 4096, 2.7, 65536.0),
                        frequency)
    {}
};

class LK4005_Motor : public LK_MotorBase {
public:
    LK4005_Motor()
        : LK_MotorBase("LK4005", nullptr, 0,
                        static_cast<TopicId>(0), static_cast<TopicId>(0),
                        LK::MotorParameters(10.0, 0.06, 4096, 2.7, 65536.0))
    {}

    LK4005_Motor(const char* name, const char* bus_name, uint16_t motor_id,
                 TopicId topic_fb, TopicId topic_cmd,
                 uint32_t frequency = 1000)
        : LK_MotorBase(name, bus_name, motor_id, topic_fb, topic_cmd,
                        LK::MotorParameters(10.0, 0.06, 4096, 2.7, 65536.0),
                        frequency)
    {}
};

using LKMotorDriver = LK4010_Motor;
using LK_Motor = LK4010_Motor;

}
}
