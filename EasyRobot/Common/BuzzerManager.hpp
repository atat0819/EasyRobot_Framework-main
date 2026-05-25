#pragma once

#include "Types.hpp"
#include "../Core/FrameworkConfig.hpp"
#include <cstdint>
#include <cstring>

extern "C" {
#include "stm32f4xx_hal.h"
}

namespace ER {
namespace Common {

class BuzzerManager {
public:
    static BuzzerManager& getInstance() {
        static BuzzerManager instance;
        return instance;
    }

    void init() {
        ring_index_ = 0;
        state_ = BuzzerState::IDLE;
        beep_count_ = 0;
        total_beeps_ = 0;
        state_start_time_ = 0;
        beep_duration_ms_ = 0;
        gap_duration_ms_ = 0;
    }

    void requestMotorRing(uint8_t motor_id) {
        if (motor_id < 1 || motor_id > 8) return;
        if (ring_index_ >= MAX_QUEUE_SIZE) return;
        
        for (uint8_t i = 0; i < ring_index_; i++) {
            if (ring_queue_[i] == motor_id) return;
        }
        ring_queue_[ring_index_++] = motor_id;
    }

    void requestRemoteRing() {
        uint8_t remote_id = 0xFF;
        if (ring_index_ >= MAX_QUEUE_SIZE) return;
        for (uint8_t i = 0; i < ring_index_; i++) {
            if (ring_queue_[i] == remote_id) return;
        }
        ring_queue_[ring_index_++] = remote_id;
    }

    void requestCommunicationRing() {
        uint8_t board_id = 0xFE;
        if (ring_index_ >= MAX_QUEUE_SIZE) return;
        for (uint8_t i = 0; i < ring_index_; i++) {
            if (ring_queue_[i] == board_id) return;
        }
        ring_queue_[ring_index_++] = board_id;
    }

    void requestIMURing() {
        uint8_t imu_id = 0xFD;
        if (ring_index_ >= MAX_QUEUE_SIZE) return;
        for (uint8_t i = 0; i < ring_index_; i++) {
            if (ring_queue_[i] == imu_id) return;
        }
        ring_queue_[ring_index_++] = imu_id;
    }

    void update() {
        uint32_t now = HAL_GetTick();

        switch (state_) {
            case BuzzerState::IDLE:
                if (now - state_start_time_ < RING_INTERVAL_MS) return;
                if (ring_index_ == 0) return;
                dequeueAndStart();
                break;

            case BuzzerState::BEEP_ON:
                if (now - state_start_time_ >= beep_duration_ms_) {
                    controlBuzzer(false);
                    state_ = BuzzerState::BEEP_OFF;
                    state_start_time_ = now;
                }
                break;

            case BuzzerState::BEEP_OFF:
                if (now - state_start_time_ >= gap_duration_ms_) {
                    beep_count_++;
                    if (beep_count_ < total_beeps_) {
                        controlBuzzer(true);
                        state_ = BuzzerState::BEEP_ON;
                        state_start_time_ = now;
                    } else {
                        state_ = BuzzerState::IDLE;
                        state_start_time_ = now;
                    }
                }
                break;
        }
    }

private:
    enum class BuzzerState : uint8_t {
        IDLE,
        BEEP_ON,
        BEEP_OFF
    };

    BuzzerManager() = default;

    void dequeueAndStart() {
        uint8_t id = ring_queue_[0];
        for (uint8_t i = 1; i < ring_index_; i++) {
            ring_queue_[i - 1] = ring_queue_[i];
        }
        ring_index_--;

        if (id == 0xFF) {
            total_beeps_ = 2;
            beep_duration_ms_ = LONG_BEEP_MS;
            gap_duration_ms_ = LONG_BEEP_MS;
        } else if (id == 0xFE) {
            total_beeps_ = 4;
            beep_duration_ms_ = LONG_BEEP_MS;
            gap_duration_ms_ = BETWEEN_BEEP_MS;
        } else if (id == 0xFD) {
            total_beeps_ = 2;
            beep_duration_ms_ = LONGLONG_BEEP_MS;
            gap_duration_ms_ = LONGLONG_BEEP_MS;
        } else {
            total_beeps_ = id * 2;
            beep_duration_ms_ = SHORT_BEEP_MS;
            gap_duration_ms_ = BETWEEN_BEEP_MS;
        }

        beep_count_ = 0;
        controlBuzzer(true);
        state_ = BuzzerState::BEEP_ON;
        state_start_time_ = HAL_GetTick();
    }

    void controlBuzzer(bool on_off) {
        extern TIM_HandleTypeDef htim4;
        if (on_off) {
            __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, BUZZER_PWM_VALUE);
        } else {
            __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0);
        }
    }

    static constexpr uint8_t MAX_QUEUE_SIZE = ER_BUZZER_MAX_QUEUE_SIZE;
    uint8_t ring_queue_[MAX_QUEUE_SIZE] = {0};
    uint8_t ring_index_ = 0;

    BuzzerState state_ = BuzzerState::IDLE;
    uint8_t beep_count_ = 0;
    uint8_t total_beeps_ = 0;
    uint32_t state_start_time_ = 0;
    uint16_t beep_duration_ms_ = 0;
    uint16_t gap_duration_ms_ = 0;

    static constexpr uint32_t RING_INTERVAL_MS = 500;
    static constexpr uint16_t BUZZER_PWM_VALUE = 238;
    static constexpr uint16_t SHORT_BEEP_MS = 100;
    static constexpr uint16_t LONG_BEEP_MS = 500;
    static constexpr uint16_t LONGLONG_BEEP_MS = 1000;
    static constexpr uint16_t BETWEEN_BEEP_MS = 100;
};

}
}
