#pragma once

#include "MotorDriver.hpp"
#include "../Core/CANBus.hpp"
#include "../Core/EventDispatcher.hpp"
#include "hardware_pool.hpp"
#include <cmath>
#include <cstring>

namespace ER {
namespace Drivers {

struct DMMotorFeedback {
    uint8_t motor_id;
    uint8_t error_code;
    float angle_rad;
    float angle_deg;
    float velocity_rad;
    float torque_nm;
    uint32_t timestamp;
};

enum class DMMotorState : uint8_t {
    IDLE = 0,
    CLEARING_ERROR = 1,
    WAITING_ENABLE = 2,
    WAITING_CONFIRM = 3,
    ENABLED = 4,
    ERROR = 5,
};

class DM_Motor : public MotorDriver {
public:
    DM_Motor()
        : MotorDriver("DM_Motor", Frequency::Freq_1000Hz, nullptr, 0,
                       static_cast<TopicId>(0), static_cast<TopicId>(0))
        , bus_name_(nullptr)
        , feedback_id_(0)
        , send_id_(0)
        , dm_state_(DMMotorState::IDLE)
        , dm_feedback_{}
        , has_received_feedback_(false)
        , state_enter_time_(0)
        , retry_count_(0)
        , p_min_(-3.141592653589793f), p_max_(3.141592653589793f)
        , v_min_(-30.0f), v_max_(30.0f)
        , t_min_(-2.0f), t_max_(2.0f)
        , kp_min_(0.0f), kp_max_(500.0f)
        , kd_min_(0.0f), kd_max_(5.0f)
    {}

    DM_Motor(const char* name, const char* bus_name, uint16_t feedback_id, uint16_t send_id,
             TopicId topic_fb, TopicId topic_cmd,
             uint32_t frequency = 1000,
             float p_min = -3.141592653589793f, float p_max = 3.141592653589793f,
             float v_min = -30.0f, float v_max = 30.0f,
             float t_min = -2.0f, float t_max = 2.0f)
        : MotorDriver(name, HzToFreq(frequency), nullptr, feedback_id, topic_fb, topic_cmd)
        , bus_name_(bus_name)
        , feedback_id_(feedback_id)
        , send_id_(send_id)
        , dm_state_(DMMotorState::IDLE)
        , dm_feedback_{}
        , has_received_feedback_(false)
        , state_enter_time_(0)
        , retry_count_(0)
        , p_min_(p_min), p_max_(p_max)
        , v_min_(v_min), v_max_(v_max)
        , t_min_(t_min), t_max_(t_max)
        , kp_min_(0.0f), kp_max_(500.0f)
        , kd_min_(0.0f), kd_max_(5.0f)
    {
        can_id_ = feedback_id;
    }

    DM_Motor(DM_Motor&& other) noexcept
        : MotorDriver(std::move(other))
        , bus_name_(other.bus_name_)
        , feedback_id_(other.feedback_id_)
        , send_id_(other.send_id_)
        , dm_state_(other.dm_state_)
        , dm_feedback_(other.dm_feedback_)
        , has_received_feedback_(other.has_received_feedback_)
        , state_enter_time_(other.state_enter_time_)
        , retry_count_(other.retry_count_)
        , p_min_(other.p_min_), p_max_(other.p_max_)
        , v_min_(other.v_min_), v_max_(other.v_max_)
        , t_min_(other.t_min_), t_max_(other.t_max_)
        , kp_min_(other.kp_min_), kp_max_(other.kp_max_)
        , kd_min_(other.kd_min_), kd_max_(other.kd_max_)
    {}

    DM_Motor& operator=(DM_Motor&& other) noexcept {
        if (this != &other) {
            MotorDriver::operator=(std::move(other));
            bus_name_ = other.bus_name_;
            feedback_id_ = other.feedback_id_;
            send_id_ = other.send_id_;
            dm_state_ = other.dm_state_;
            dm_feedback_ = other.dm_feedback_;
            has_received_feedback_ = other.has_received_feedback_;
            state_enter_time_ = other.state_enter_time_;
            retry_count_ = other.retry_count_;
            p_min_ = other.p_min_; p_max_ = other.p_max_;
            v_min_ = other.v_min_; v_max_ = other.v_max_;
            t_min_ = other.t_min_; t_max_ = other.t_max_;
            kp_min_ = other.kp_min_; kp_max_ = other.kp_max_;
            kd_min_ = other.kd_min_; kd_max_ = other.kd_max_;
        }
        return *this;
    }

    bool on_init() override {
        if (!bus_ && bus_name_) {
            bus_ = HardwarePool::get_can_bus(bus_name_);
        }
        if (!bus_) {
            set_error(0x01);
            // LOG_E("DM Motor Error: CAN_Bus is null (bus_name=%s)",
            //       name, bus_name_ ? bus_name_ : "null");
            return false;
        }
        bus_->attach_device(feedback_id_, this);
        transition_dm_state(DMMotorState::CLEARING_ERROR);
        clear_error();
        // LOG_I("DM Motor initialized, Bus: %s, Feedback ID: 0x%03X, Send ID: 0x%03X",
        //       name, bus_name_, feedback_id_, send_id_);
        return true;
    }

    void on_can_rx(uint8_t* data, uint32_t len) override {
        if (len < 6) return;

        dm_feedback_.motor_id = data[0] & 0x0F;
        dm_feedback_.error_code = (data[0] >> 4) & 0x0F;
        has_received_feedback_ = true;

        uint16_t angle_raw = (data[1] << 8) | data[2];
        uint16_t vel_raw = (data[3] << 4) | (data[4] >> 4);
        uint16_t tor_raw = ((data[4] & 0x0F) << 8) | data[5];

        dm_feedback_.angle_rad = uintToFloat(angle_raw, p_min_, p_max_, 16);
        dm_feedback_.angle_deg = dm_feedback_.angle_rad * 57.295779513082323f;
        dm_feedback_.velocity_rad = uintToFloat(vel_raw, v_min_, v_max_, 12);
        dm_feedback_.torque_nm = uintToFloat(tor_raw, t_min_, t_max_, 12);
        dm_feedback_.timestamp = HAL_GetTick();

        MotorFeedback fb;
        fb.angle = static_cast<int16_t>(dm_feedback_.angle_deg * 8192.0f / 360.0f);
        fb.speed = static_cast<int16_t>(dm_feedback_.velocity_rad * 60.0f / (2.0f * 3.14159265f));
        fb.torque = static_cast<int16_t>(dm_feedback_.torque_nm * 1000.0f);
        fb.temperature = (len >= 7) ? data[6] : 0;
        fb.timestamp = dm_feedback_.timestamp;
        publish_feedback(fb);
    }

    void on_update() override {
        run_state_machine();

        if (dm_state_ == DMMotorState::ENABLED) {
            uint32_t now = HAL_GetTick();
            uint32_t last_rx = last_rx_time_.load(std::memory_order_acquire);
            bool is_off = offline_.load(std::memory_order_acquire);

            if (last_rx != 0 && (now - last_rx) > state_watch_.getTimeout()) {
                if (!is_off) {
                    offline_.store(true, std::memory_order_release);
                    emit_motor_offline(static_cast<uint8_t>(can_id_ & 0xFF));
                }
                safe_shutdown();
                transition_dm_state(DMMotorState::CLEARING_ERROR);
                return;
            }

            const MotorCommand* cmd = cmd_topic_->subscribe();
            if (cmd && !is_off) {
                apply_command(cmd->current);
            } else {
                ctrlMit(0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            }
        }
    }

    constexpr uint32_t get_frequency() const { return 1000; }

    DMMotorState get_dm_state() const { return dm_state_; }
    const DMMotorFeedback& get_dm_feedback() const { return dm_feedback_; }
    bool is_dm_enabled() const { return dm_state_ == DMMotorState::ENABLED; }

    void ctrlMit(float pos, float vel, float kp, float kd, float torque) {
        if (!bus_) return;

        uint16_t pos_tmp = floatToUint(pos, p_min_, p_max_, 16);
        uint16_t vel_tmp = floatToUint(vel, v_min_, v_max_, 12);
        uint16_t kp_tmp = floatToUint(kp, kp_min_, kp_max_, 12);
        uint16_t kd_tmp = floatToUint(kd, kd_min_, kd_max_, 12);
        uint16_t tor_tmp = floatToUint(torque, t_min_, t_max_, 12);

        uint8_t tx_data[8];
        tx_data[0] = (pos_tmp >> 8);
        tx_data[1] = pos_tmp & 0xFF;
        tx_data[2] = (vel_tmp >> 4);
        tx_data[3] = ((vel_tmp & 0xF) << 4) | (kp_tmp >> 8);
        tx_data[4] = kp_tmp & 0xFF;
        tx_data[5] = (kd_tmp >> 4);
        tx_data[6] = ((kd_tmp & 0xF) << 4) | (tor_tmp >> 8);
        tx_data[7] = tor_tmp & 0xFF;

        bus_->send_no_wait(send_id_, tx_data, 8);
    }

protected:
    void apply_command(int16_t current) override {
        float torque = static_cast<float>(current) / 1000.0f;
        if (torque > t_max_) torque = t_max_;
        else if (torque < t_min_) torque = t_min_;
        ctrlMit(0.0f, 0.0f, 0.0f, 0.5f, torque);
    }

    void safe_shutdown() override {
        disable();
        ctrlMit(0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    }

    void enable() {
        if (!bus_) return;
        uint8_t tx_data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
        bus_->send_no_wait(send_id_, tx_data, 8);
        // LOG_D("DM Motor enable command sent, Send ID: 0x%03X", name, send_id_);
    }

    void disable() {
        if (!bus_) return;
        uint8_t tx_data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
        bus_->send_no_wait(send_id_, tx_data, 8);
        // LOG_D("DM Motor disable command sent, Send ID: 0x%03X", name, send_id_);
    }

    void clear_error() {
        if (!bus_) return;
        uint8_t tx_data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB};
        bus_->send_no_wait(send_id_, tx_data, 8);
        // LOG_D("DM Motor clear error command sent, Send ID: 0x%03X", name, send_id_);
    }

    void transition_dm_state(DMMotorState new_state) {
        dm_state_ = new_state;
        state_enter_time_ = HAL_GetTick();
        retry_count_ = 0;
    }

    void run_state_machine() {
        uint32_t now = HAL_GetTick();
        uint32_t elapsed = now - state_enter_time_;

        switch (dm_state_) {
            case DMMotorState::IDLE:
                transition_dm_state(DMMotorState::CLEARING_ERROR);
                clear_error();
                break;

            case DMMotorState::CLEARING_ERROR:
                if (has_received_feedback_ && dm_feedback_.error_code == 0) {
                    enable();
                    transition_dm_state(DMMotorState::WAITING_CONFIRM);
                } else if (elapsed > 50) {
                    retry_count_++;
                    if (retry_count_ > 100) {
                        dm_state_ = DMMotorState::ERROR;
                        // LOG_E("DM Motor ERROR: max retries exceeded (%lu)", name, retry_count_);
                        break;
                    }
                    clear_error();
                    state_enter_time_ = now;
                    // if (retry_count_ % 20 == 0) {
                    //     LOG_D("DM Motor clearing error... retry=%lu, fb=%d, err=%d",
                    //           name, retry_count_, has_received_feedback_, dm_feedback_.error_code);
                    // }
                }
                break;

            case DMMotorState::WAITING_CONFIRM:
                if (has_received_feedback_ && dm_feedback_.error_code == 1) {
                    dm_state_ = DMMotorState::ENABLED;
                    offline_.store(false, std::memory_order_release);
                    // LOG_I("DM Motor ENABLED", name);
                } else if (has_received_feedback_ && dm_feedback_.error_code > 1) {
                    transition_dm_state(DMMotorState::CLEARING_ERROR);
                    clear_error();
                    // LOG_W("DM Motor error_code=%d, retrying clear", name, dm_feedback_.error_code);
                } else if (elapsed > 100) {
                    retry_count_++;
                    if (retry_count_ <= 3) {
                        enable();
                        // LOG_W("DM Motor enable timeout, resending enable (retry=%lu)", name, retry_count_);
                    } else {
                        transition_dm_state(DMMotorState::CLEARING_ERROR);
                        clear_error();
                        // LOG_E("DM Motor enable failed after %lu retries, restarting from clear", name, retry_count_);
                    }
                    state_enter_time_ = now;
                }
                break;

            case DMMotorState::ENABLED:
                if (has_received_feedback_ && dm_feedback_.error_code != 1) {
                    transition_dm_state(DMMotorState::CLEARING_ERROR);
                    clear_error();
                    LOG_W("DM Motor lost enable (error_code=%d), restarting", dm_feedback_.error_code);
                }
                break;

            case DMMotorState::ERROR:
                break;
        }
    }

private:
    float uintToFloat(int x_int, float x_min, float x_max, int bits) {
        float span = x_max - x_min;
        return static_cast<float>(x_int) * span / static_cast<float>((1 << bits) - 1) + x_min;
    }

    int floatToUint(float x, float x_min, float x_max, int bits) {
        float span = x_max - x_min;
        return static_cast<int>((x - x_min) * static_cast<float>((1 << bits) - 1) / span);
    }

    uint16_t feedback_id_;
    uint16_t send_id_;
    const char* bus_name_;
    DMMotorState dm_state_;
    DMMotorFeedback dm_feedback_;
    bool has_received_feedback_;
    uint32_t state_enter_time_;
    uint32_t retry_count_;

    float p_min_, p_max_;
    float v_min_, v_max_;
    float t_min_, t_max_;
    float kp_min_, kp_max_;
    float kd_min_, kd_max_;
};

using DMJ4310 = DM_Motor;
using DMS2325 = DM_Motor;
using DMJ4340 = DM_Motor;

}
}
