#include "HALCallbacks.hpp"
#include "robot_factory.hpp"
#include "Core/FastTopic.hpp"
#include "Core/Types.hpp"
#include "Core/EasyLog.hpp"
#include "EasyRobot_Plot.h"
#include "topics.hpp"

#ifdef ROBOT_HAS_DM_MOTOR
#include "Drivers/DM_Motor.hpp"
#endif

extern "C" {

void er_uart_idle_check(UART_HandleTypeDef *huart) {
    ER::HALBridge::uart_idle_check(huart);
}

void er_uart_rx_complete(UART_HandleTypeDef *huart) {
    // static uint32_t uart8_rx_count = 0;
    // if (huart->Instance == UART8) {
    //     uart8_rx_count++;
    //     if (uart8_rx_count <= 10 || uart8_rx_count % 100 == 0) {
    //         LOG_D("[HAL] UART8 RX complete #%lu", uart8_rx_count);
    //     }
    // }
    ER::HALBridge::uart_rx_complete(huart);
}

void er_can_rx_fifo0_callback(CAN_HandleTypeDef *hcan) {
    ER::HALBridge::can_rx_fifo0_callback(hcan);
}

void er_can_rx_fifo1_callback(CAN_HandleTypeDef *hcan) {
    ER::HALBridge::can_rx_fifo1_callback(hcan);
}

}

extern "C" void er_print_motor_feedback(void) {
#if defined(ER_TOPIC_ID_MOTOR_FL_FB) && defined(ER_TOPIC_ID_MOTOR_FR_FB) && \
    defined(ER_TOPIC_ID_MOTOR_BL_FB) && defined(ER_TOPIC_ID_MOTOR_BR_FB)
    auto& motor_fl_topic = ER::get_topic<ER::MotorFeedback>(ER::TopicId::MOTOR_FL_FB);
    auto& motor_fr_topic = ER::get_topic<ER::MotorFeedback>(ER::TopicId::MOTOR_FR_FB);
    auto& motor_bl_topic = ER::get_topic<ER::MotorFeedback>(ER::TopicId::MOTOR_BL_FB);
    auto& motor_br_topic = ER::get_topic<ER::MotorFeedback>(ER::TopicId::MOTOR_BR_FB);
    
    const ER::MotorFeedback* fl = motor_fl_topic.subscribe();
    const ER::MotorFeedback* fr = motor_fr_topic.subscribe();
    const ER::MotorFeedback* bl = motor_bl_topic.subscribe();
    const ER::MotorFeedback* br = motor_br_topic.subscribe();
    
    if (fl && fr && bl && br) {
        // LOG_D(
        //     "[Motor] FL: A=%d S=%d T=%d (%d°C) | "
        //     "FR: A=%d S=%d T=%d (%d°C) | "
        //     "BL: A=%d S=%d T=%d (%d°C) | "
        //     "BR: A=%d S=%d T=%d (%d°C)",
        //     fl->angle, fl->speed, fl->torque, fl->temperature,
        //     fr->angle, fr->speed, fr->torque, fr->temperature,
        //     bl->angle, bl->speed, bl->torque, bl->temperature,
        //     br->angle, br->speed, br->torque, br->temperature);
    }
#endif
}

extern "C" void er_print_motor_angles(void) {
#ifdef ROBOT_HAS_DM_MOTOR
    auto& yaw = ER::Generated::yaw_motor();
    auto& pitch1 = ER::Generated::pitch_motor1();
    auto& pitch2 = ER::Generated::pitch_motor2();
    
    const auto& yaw_fb = yaw.get_dm_feedback();
    const auto& pitch1_fb = pitch1.get_dm_feedback();
    const auto& pitch2_fb = pitch2.get_dm_feedback();
    
    int yaw_deg = static_cast<int>(yaw_fb.angle_deg * 100);
    int pitch1_deg = static_cast<int>(pitch1_fb.angle_deg * 100);
    int pitch2_deg = static_cast<int>(pitch2_fb.angle_deg * 100);
    
    // LOG_D("[Motor] Yaw: %d.%02d deg | Pitch1: %d.%02d deg | Pitch2: %d.%02d deg | "
    //      "State: Y=%d P1=%d P2=%d",
    //   yaw_deg / 100, yaw_deg % 100,
    //   pitch1_deg / 100, pitch1_deg % 100,
    //   pitch2_deg / 100, pitch2_deg % 100,
    //   static_cast<int>(yaw.get_dm_state()),
    //   static_cast<int>(pitch1.get_dm_state()),
    //   static_cast<int>(pitch2.get_dm_state()));
#else
    LOG_D("[Motor] Non-DM motor config");
#endif
}

extern "C" void er_print_remote_data(void) {
    auto& remote_topic = ER::get_topic<ER::RemoteData>(ER::TopicId::REMOTE_DT7_FB);
    const ER::RemoteData* data = remote_topic.subscribe();
    
    if (data) {
        int left_x = static_cast<int>(data->left_x * 100);
        int left_y = static_cast<int>(data->left_y * 100);
        int right_x = static_cast<int>(data->right_x * 100);
        int right_y = static_cast<int>(data->right_y * 100);
        
        LOG_D("[Remote] LX: %d.%02d | LY: %d.%02d | RX: %d.%02d | RY: %d.%02d | "
                             "S1: %d | S2: %d | KB: 0x%04X | Age: %lums",
                          left_x / 100, (left_x < 0 ? -left_x : left_x) % 100,
                          left_y / 100, (left_y < 0 ? -left_y : left_y) % 100,
                          right_x / 100, (right_x < 0 ? -right_x : right_x) % 100,
                          right_y / 100, (right_y < 0 ? -right_y : right_y) % 100,
                          data->s1, data->s2, data->keyboard,
                          HAL_GetTick() - data->timestamp);
    } else {
        LOG_W("[Remote] No data available");
    }
}

extern "C" void er_print_imu_data(void) {
#if defined(ER_TOPIC_ID_IMU_DATA)
    auto& imu_topic = ER::get_topic<ER::IMUData>(ER::TopicId::IMU_DATA);
    const ER::IMUData* data = imu_topic.subscribe();
    
    if (data) {
        int yaw = static_cast<int>(data->angle[2] * 100);
        int pitch = static_cast<int>(data->angle[1] * 100);
        int roll = static_cast<int>(data->angle[0] * 100);
        
        int gyro_x = static_cast<int>(data->gyro[0] * 100);
        int gyro_y = static_cast<int>(data->gyro[1] * 100);
        int gyro_z = static_cast<int>(data->gyro[2] * 100);
        
        uint32_t age = HAL_GetTick() - data->timestamp;
        
        // LOG_D("[IMU] Yaw: %d.%02d | Pitch: %d.%02d | Roll: %d.%02d | "
        //      "Gyro: [%d.%02d, %d.%02d, %d.%02d] | Age: %lums",
        //   yaw / 100, (yaw < 0 ? -yaw : yaw) % 100,
        //   pitch / 100, (pitch < 0 ? -pitch : pitch) % 100,
        //   roll / 100, (roll < 0 ? -roll : roll) % 100,
        //   gyro_x / 100, (gyro_x < 0 ? -gyro_x : gyro_x) % 100,
        //   gyro_y / 100, (gyro_y < 0 ? -gyro_y : gyro_y) % 100,
        //   gyro_z / 100, (gyro_z < 0 ? -gyro_z : gyro_z) % 100,
        //   age);
    } else {
        LOG_W("[IMU] No data available");
    }
#elif defined(ER_TOPIC_ID_IMU_YAW_ANGLE)
    auto& imu_topic = ER::get_topic<ER::IMUData>(ER::TopicId::IMU_YAW_ANGLE);
    const ER::IMUData* data = imu_topic.subscribe();
    
    if (data) {
        int yaw = static_cast<int>(data->angle[2] * 100);
        int pitch = static_cast<int>(data->angle[1] * 100);
        int roll = static_cast<int>(data->angle[0] * 100);
        
        int gyro_x = static_cast<int>(data->gyro[0] * 100);
        int gyro_y = static_cast<int>(data->gyro[1] * 100);
        int gyro_z = static_cast<int>(data->gyro[2] * 100);
        
        uint32_t age = HAL_GetTick() - data->timestamp;
        
        // LOG_D("[IMU] Yaw: %d.%02d | Pitch: %d.%02d | Roll: %d.%02d | "
        //      "Gyro: [%d.%02d, %d.%02d, %d.%02d] | Age: %lums",
        //   yaw / 100, (yaw < 0 ? -yaw : yaw) % 100,
        //   pitch / 100, (pitch < 0 ? -pitch : pitch) % 100,
        //   roll / 100, (roll < 0 ? -roll : roll) % 100,
        //   gyro_x / 100, (gyro_x < 0 ? -gyro_x : gyro_x) % 100,
        //   gyro_y / 100, (gyro_y < 0 ? -gyro_y : gyro_y) % 100,
        //   gyro_z / 100, (gyro_z < 0 ? -gyro_z : gyro_z) % 100,
        //   age);
    } else {
        LOG_W("[IMU] No data available");
    }
#else
    LOG_W("[IMU] No IMU topic configured");
#endif
}
