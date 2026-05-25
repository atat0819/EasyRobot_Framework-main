#pragma once

#include "../Core/BaseModule.hpp"
#include "../Core/FastTopic.hpp"
#include "../Core/CANBus.hpp"
#include "../Core/Types.hpp"
#include "../Core/EventDispatcher.hpp"
#include "../Common/StateWatch.hpp"
#include <cstdint>
#include <atomic>

namespace ER {

class MotorDriver : public BaseModule, public CAN_Device {
public:
    MotorDriver(const char* name, Frequency freq,
                CAN_Bus* bus, uint16_t can_id,
                TopicId topic_fb, TopicId topic_cmd,
                uint32_t offline_timeout_ms = 50)
        : BaseModule(name, freq)
        , CAN_Device(bus, can_id)
        , can_id_(can_id)
        , fb_topic_(&get_topic<MotorFeedback>(topic_fb))
        , cmd_topic_(&get_topic<MotorCommand>(topic_cmd))
        , state_watch_(offline_timeout_ms)
        , last_rx_time_(0)
        , offline_(true)
    {}

    MotorDriver(MotorDriver&& other) noexcept
        : BaseModule(std::move(other))
        , CAN_Device(std::move(other))
        , can_id_(other.can_id_)
        , fb_topic_(other.fb_topic_)
        , cmd_topic_(other.cmd_topic_)
        , state_watch_(other.state_watch_.getTimeout())
        , last_rx_time_(other.last_rx_time_.load(std::memory_order_relaxed))
        , offline_(other.offline_.load(std::memory_order_relaxed))
    {
        other.fb_topic_ = nullptr;
        other.cmd_topic_ = nullptr;
    }

    MotorDriver& operator=(MotorDriver&& other) noexcept {
        if (this != &other) {
            BaseModule::operator=(std::move(other));
            CAN_Device::operator=(std::move(other));
            can_id_ = other.can_id_;
            fb_topic_ = other.fb_topic_;
            cmd_topic_ = other.cmd_topic_;
            last_rx_time_.store(other.last_rx_time_.load(std::memory_order_relaxed), std::memory_order_relaxed);
            offline_.store(other.offline_.load(std::memory_order_relaxed), std::memory_order_relaxed);
            other.fb_topic_ = nullptr;
            other.cmd_topic_ = nullptr;
        }
        return *this;
    }

    bool on_init() override {
        if (bus_) {
            bus_->attach_device(can_id_, this);
        }
        return true;
    }

    void on_update() override {
        uint32_t now = HAL_GetTick();
        uint32_t last_rx = last_rx_time_.load(std::memory_order_acquire);
        bool is_off = offline_.load(std::memory_order_acquire);
        
        if (last_rx != 0 && (now - last_rx) > state_watch_.getTimeout()) {
            if (!is_off) {
                offline_.store(true, std::memory_order_release);
                emit_motor_offline(static_cast<uint8_t>(can_id_ & 0xFF));
            }
            safe_shutdown();
            return;
        }

        const MotorCommand* cmd = cmd_topic_->subscribe();
        if (cmd && !is_off) {
            apply_command(cmd->current);
        }
    }

    void on_error(uint32_t code) override {
        safe_shutdown();
    }

    void on_stop() override {
        safe_shutdown();
    }

    bool on_resume() override {
        return true;
    }

    bool is_offline() const { return offline_.load(std::memory_order_acquire); }
    uint16_t get_can_id() const { return can_id_; }

protected:
    virtual void apply_command(int16_t value) = 0;
    virtual void safe_shutdown() = 0;

    void publish_feedback(const MotorFeedback& fb) {
        last_rx_time_.store(HAL_GetTick(), std::memory_order_release);
        offline_.store(false, std::memory_order_release);
        state_watch_.updateTime();
        state_watch_.updateLastTime();
        state_watch_.checkStatus();
        fb_topic_->publish(fb);
    }

    uint16_t can_id_;
    FastTopic<MotorFeedback>* fb_topic_;
    FastTopic<MotorCommand>* cmd_topic_;
    Common::StateWatch state_watch_;
    std::atomic<uint32_t> last_rx_time_;
    std::atomic<bool> offline_;
};

}
