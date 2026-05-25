#pragma once

#include <cstdint>
#include <cstring>
#include <array>

extern "C" {
#include "can.h"
}

namespace ER {
namespace Tests {

class Chassis3508Test {
public:
    Chassis3508Test(CAN_HandleTypeDef* hcan);
    ~Chassis3508Test() = default;
    
    void init();
    void update();
    void enable_test_mode(bool enable);
    
    void set_motor_current(uint8_t motor_id, int16_t current);
    void set_all_motors(int16_t current1, int16_t current2, int16_t current3, int16_t current4);
    
    float get_motor_speed(uint8_t motor_id) const;
    float get_motor_speed_rpm(uint8_t motor_id) const;
    float get_motor_angle(uint8_t motor_id) const;
    float get_motor_temperature(uint8_t motor_id) const;
    bool is_motor_online(uint8_t motor_id) const;
    
    void parse_motor_feedback(uint8_t motor_idx, uint8_t* data);
    
private:
    struct MotorFeedback {
        int16_t angle;
        int16_t speed;
        int16_t torque;
        uint8_t temperature;
        uint32_t timestamp;
    };
    
    void send_can_message();
    
    CAN_HandleTypeDef* hcan_;
    
    std::array<int16_t, 4> motor_currents_;
    std::array<MotorFeedback, 4> motor_feedbacks_;
    std::array<uint32_t, 4> last_rx_times_;
    
    bool test_mode_enabled_;
    uint32_t test_start_time_;
    int16_t test_current_;
    
    static constexpr uint16_t CAN_TX_ID = 0x200;
    static constexpr uint16_t CAN_RX_BASE_ID = 0x201;
    static constexpr uint32_t OFFLINE_TIMEOUT_MS = 500;
    static constexpr float REDUCTION_RATIO = 268.0f / 17.0f;  // 3508减速比 ≈ 15.76
};

}
}
