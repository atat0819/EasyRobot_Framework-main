#include "Chassis3508Test.hpp"
#undef LOG_TAG
#define LOG_TAG "Chassis3508Test"
#include "../Core/EasyLog.hpp"




namespace ER {
namespace Tests {

Chassis3508Test::Chassis3508Test(CAN_HandleTypeDef* hcan)
    : hcan_(hcan)
    , test_mode_enabled_(false)
    , test_start_time_(0)
    , test_current_(0)
{
    motor_currents_.fill(0);
    last_rx_times_.fill(0);
}

void Chassis3508Test::init() {

    // LOG_I("  Chassis3508Test::init()");



}

void Chassis3508Test::update() {
    uint32_t current_time = HAL_GetTick();
    
    if (test_mode_enabled_) {
        uint32_t elapsed = current_time - test_start_time_;
        
        if (elapsed < 2000) {
            test_current_ = 0;

        } else if (elapsed < 4000) {
            test_current_ = 500;

        } else if (elapsed < 6000) {
            test_current_ = -500;

        } else if (elapsed < 8000) {
            test_current_ = 250;

        } else {
            test_current_ = 0;
            test_mode_enabled_ = false;

        }
        
        set_all_motors(test_current_, test_current_, test_current_, test_current_);
    }
    
    static uint32_t last_print_time = 0;
    if (current_time - last_print_time > 500) {
        last_print_time = current_time;
        
        for (int i = 0; i < 4; i++) {
            bool online = is_motor_online(i + 1);
            float speed_rpm = get_motor_speed_rpm(i + 1);
            float angle = get_motor_angle(i + 1);
            float temp = get_motor_temperature(i + 1);
            
            (void)online;
            (void)speed_rpm;
            (void)angle;
            (void)temp;
            // LOG_I("[Motor%d] Online:%d Speed:%d.%d RPM Angle:%d.%d° Temp:%d°C", ,
            //     i + 1,
            //     online ? 1 : 0,
            //     (int)speed_rpm, abs((int)(speed_rpm * 10) % 10),
            //     (int)angle, abs((int)(angle * 10) % 10),
            //     (int)temp);
        }
    }
    
    send_can_message();
}

void Chassis3508Test::enable_test_mode(bool enable) {
    test_mode_enabled_ = enable;
    if (enable) {
        test_start_time_ = HAL_GetTick();

    } else {
        set_all_motors(0, 0, 0, 0);

    }
}

void Chassis3508Test::set_motor_current(uint8_t motor_id, int16_t current) {
    if (motor_id >= 1 && motor_id <= 4) {
        motor_currents_[motor_id - 1] = current;
    }
}

void Chassis3508Test::set_all_motors(int16_t current1, int16_t current2, int16_t current3, int16_t current4) {
    motor_currents_[0] = current1;
    motor_currents_[1] = current2;
    motor_currents_[2] = current3;
    motor_currents_[3] = current4;
}

float Chassis3508Test::get_motor_speed(uint8_t motor_id) const {
    if (motor_id >= 1 && motor_id <= 4) {
        return static_cast<float>(motor_feedbacks_[motor_id - 1].speed);
    }
    return 0.0f;
}

float Chassis3508Test::get_motor_speed_rpm(uint8_t motor_id) const {
    if (motor_id >= 1 && motor_id <= 4) {
        float rotor_speed = static_cast<float>(motor_feedbacks_[motor_id - 1].speed);
        return rotor_speed / REDUCTION_RATIO;
    }
    return 0.0f;
}

float Chassis3508Test::get_motor_angle(uint8_t motor_id) const {
    if (motor_id >= 1 && motor_id <= 4) {
        float angle = motor_feedbacks_[motor_id - 1].angle * 360.0f / 8192.0f;
        return angle;
    }
    return 0.0f;
}

float Chassis3508Test::get_motor_temperature(uint8_t motor_id) const {
    if (motor_id >= 1 && motor_id <= 4) {
        return static_cast<float>(motor_feedbacks_[motor_id - 1].temperature);
    }
    return 0.0f;
}

bool Chassis3508Test::is_motor_online(uint8_t motor_id) const {
    if (motor_id >= 1 && motor_id <= 4) {
        uint32_t last_rx = last_rx_times_[motor_id - 1];
        if (last_rx == 0) return false;
        return (HAL_GetTick() - last_rx) < OFFLINE_TIMEOUT_MS;
    }
    return false;
}

void Chassis3508Test::send_can_message() {
    CAN_TxHeaderTypeDef tx_header;
    tx_header.StdId = CAN_TX_ID;
    tx_header.ExtId = 0;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = 8;
    tx_header.TransmitGlobalTime = DISABLE;
    
    uint8_t tx_data[8];
    for (int i = 0; i < 4; i++) {
        tx_data[i * 2] = (motor_currents_[i] >> 8) & 0xFF;
        tx_data[i * 2 + 1] = motor_currents_[i] & 0xFF;
    }
    
    uint32_t mailbox;
    if (HAL_CAN_AddTxMessage(hcan_, &tx_header, tx_data, &mailbox) != HAL_OK) {

    }
}

void Chassis3508Test::parse_motor_feedback(uint8_t motor_idx, uint8_t* data) {
    if (motor_idx >= 4) return;
    
    motor_feedbacks_[motor_idx].angle = (data[0] << 8) | data[1];
    motor_feedbacks_[motor_idx].speed = (data[2] << 8) | data[3];
    motor_feedbacks_[motor_idx].torque = (data[4] << 8) | data[5];
    motor_feedbacks_[motor_idx].temperature = data[6];
    motor_feedbacks_[motor_idx].timestamp = HAL_GetTick();
    
    last_rx_times_[motor_idx] = HAL_GetTick();
}

}
}
