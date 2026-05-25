#pragma once

#include <cstdint>
#include "Types.hpp"

extern "C" {
#include "stm32f4xx_hal.h"
}

namespace ER {

enum class KeyState : uint8_t {
    IDLE = 0,
    PRESSED_DOWN,
    HOLDING,
    RELEASED_UP
};

constexpr const char* key_state_to_string(KeyState state) {
    switch (state) {
        case KeyState::IDLE:         return "IDLE";
        case KeyState::PRESSED_DOWN: return "PRESSED_DOWN";
        case KeyState::HOLDING:      return "HOLDING";
        case KeyState::RELEASED_UP:  return "RELEASED_UP";
        default:                     return "UNKNOWN";
    }
}

class VirtualButton {
public:
    void update(bool is_pressed) {
        if (is_pressed && !last_state_) {
            state_ = KeyState::PRESSED_DOWN;
            press_time_ = HAL_GetTick();
        } else if (is_pressed && last_state_) {
            state_ = KeyState::HOLDING;
        } else if (!is_pressed && last_state_) {
            state_ = KeyState::RELEASED_UP;
        } else {
            state_ = KeyState::IDLE;
        }
        last_state_ = is_pressed;
    }

    KeyState get_state() const { return state_; }
    
    bool is_pressed_down() const { return state_ == KeyState::PRESSED_DOWN; }
    bool is_holding() const { return state_ == KeyState::HOLDING; }
    bool is_released_up() const { return state_ == KeyState::RELEASED_UP; }
    bool is_idle() const { return state_ == KeyState::IDLE; }
    
    bool is_long_pressed(uint32_t ms) const {
        if (state_ == KeyState::HOLDING || state_ == KeyState::PRESSED_DOWN) {
            return (HAL_GetTick() - press_time_) >= ms;
        }
        return false;
    }
    
    uint32_t get_press_duration() const {
        if (state_ == KeyState::HOLDING || state_ == KeyState::PRESSED_DOWN) {
            return HAL_GetTick() - press_time_;
        }
        return 0;
    }

private:
    bool last_state_ = false;
    KeyState state_ = KeyState::IDLE;
    uint32_t press_time_ = 0;
};

namespace KeyCode {

// S1 拨杆：position 1=UP, 2=DOWN, 3=MID
constexpr uint32_t RC_S1_UP    = 0x0001;
constexpr uint32_t RC_S1_DOWN  = 0x0002;
constexpr uint32_t RC_S1_MID   = 0x0003;

// S2 拨杆：position 1=UP, 2=DOWN, 3=MID
constexpr uint32_t RC_S2_UP    = 0x0004;
constexpr uint32_t RC_S2_DOWN  = 0x0005;
constexpr uint32_t RC_S2_MID   = 0x0006;

constexpr uint32_t KB_W        = 0x0100;
constexpr uint32_t KB_A        = 0x0101;
constexpr uint32_t KB_S        = 0x0102;
constexpr uint32_t KB_D        = 0x0103;
constexpr uint32_t KB_SHIFT    = 0x0104;
constexpr uint32_t KB_CTRL     = 0x0105;
constexpr uint32_t KB_Q        = 0x0106;
constexpr uint32_t KB_E        = 0x0107;
constexpr uint32_t KB_R        = 0x0108;
constexpr uint32_t KB_F        = 0x0109;
constexpr uint32_t KB_G        = 0x010A;
constexpr uint32_t KB_Z        = 0x010B;
constexpr uint32_t KB_X        = 0x010C;
constexpr uint32_t KB_C        = 0x010D;
constexpr uint32_t KB_V        = 0x010E;
constexpr uint32_t KB_B        = 0x010F;
constexpr uint32_t KB_SPACE    = 0x0110;

constexpr uint32_t MOUSE_LEFT  = 0x0200;
constexpr uint32_t MOUSE_RIGHT = 0x0201;

constexpr uint32_t CUSTOM_BASE = 0x1000;

}

inline uint32_t make_rc_switch_code(uint8_t switch_id, uint8_t position) {
    if (switch_id == 1) {
        return KeyCode::RC_S1_UP + (position - 1);
    } else if (switch_id == 2) {
        return KeyCode::RC_S2_UP + (position - 1);
    }
    return 0;
}

inline uint32_t make_kb_code(uint16_t key_index) {
    return KeyCode::KB_W + key_index;
}

}
